#pragma once

#include "drone_city_nav/route_3d.hpp"

#include <cmath>
#include <cstdint>
#include <span>
#include <sstream>
#include <string>
#include <string_view>

#include "production_mppi_diagnostics_snapshot.hpp"

namespace drone_city_nav {

[[nodiscard]] const char*
productionPlanningSearchKindName(ProductionPlanningSearchKind kind) noexcept;

namespace {

[[nodiscard]] inline double finiteOrNegative(const double value) noexcept {
  return std::isfinite(value) ? value : -1.0;
}

[[nodiscard]] inline ConstrainedRouteObservation
diagnosticRouteConstraint(const ProductionMppiDiagnosticsSnapshot& snapshot,
                          const RouteEnvelopeConfig& route_envelope_config,
                          const double diagnostics_distance_m) {
  const mppi::MppiTickInput& input = snapshot.input;
  const CertifiedRouteSuffix3D* const execution_route = snapshot.execution_route.get();
  const CompiledTrajectory3D* const geometry =
      execution_route != nullptr ? execution_route->geometry.get() : nullptr;
  const std::span<const RouteSample3D> route =
      snapshot.route_projection_valid && geometry != nullptr && geometry->route
          ? std::span<const RouteSample3D>{*geometry->route}
          : std::span<const RouteSample3D>{};
  const std::span<const ConstrainedRouteSpan> spans =
      geometry != nullptr && geometry->constrained_spans
          ? std::span<const ConstrainedRouteSpan>{*geometry->constrained_spans}
          : std::span<const ConstrainedRouteSpan>{};
  return observeConstrainedRoute(
      route, spans,
      execution_route != nullptr ? execution_route->identity.generation : 0U,
      snapshot.route_station_m,
      Point3{input.initial_state.x, input.initial_state.y, input.initial_state.z},
      Vec3{input.initial_state.vx, input.initial_state.vy, input.initial_state.vz},
      route_envelope_config, diagnostics_distance_m);
}

[[nodiscard]] inline std::string
persistentPlannerInfoFields(const ProductionPersistentPlannerTelemetry3D& planner) {
  std::ostringstream fields;
  fields << " planner=persistent_dstar_lite_3d"
         << " planner_invoked=" << (planner.invoked ? "true" : "false")
         << " planner_input=" << plannerInputStatus3DName(planner.input_status)
         << " planner_progress=" << searchProgress3DName(planner.progress)
         << " planner_candidate_published=" << (planner.executable ? "true" : "false")
         << " planner_incumbent_available="
         << (planner.incumbent_available ? "true" : "false")
         << " planner_search_state_reused="
         << (planner.search_state_reused ? "true" : "false")
         << " planner_occupied_world_unchanged="
         << (planner.occupied_world_unchanged ? "true" : "false")
         << " planner_incumbent_retained="
         << (planner.incumbent_retained ? "true" : "false")
         << " planner_mission_epoch=" << planner.mission_epoch
         << " planner_planned_on_revision=" << planner.planned_on_revision
         << " planner_occupied_fingerprint=" << planner.occupied_fingerprint
         << " planner_search_generation=" << planner.search_generation
         << " planner_repair_generation=" << planner.repair_generation
         << " planner_expansions=" << planner.expansions
         << " planner_changed_occupied_voxels=" << planner.changed_occupied_voxels
         << " planner_affected_lattice_states=" << planner.affected_lattice_states
         << " planner_repair_lattice_states_processed="
         << planner.repair_lattice_states_processed
         << " planner_repair_lattice_states_pending="
         << planner.repair_lattice_states_pending
         << " planner_repair_pending=" << (planner.repair_pending ? "true" : "false")
         << " planner_feasibility_attempted="
         << (planner.feasibility_attempted ? "true" : "false")
         << " planner_feasibility_route_found="
         << (planner.feasibility_route_found ? "true" : "false")
         << " planner_feasibility_expansions=" << planner.feasibility_expansions
         << " planner_records=" << planner.records
         << " planner_open_entries=" << planner.open_entries
         << " planner_shortcut_checks=" << planner.shortcut_checks
         << " planner_shortcuts_applied=" << planner.shortcuts_applied
         << " planner_lattice_edge_queries=" << planner.lattice_edge_queries
         << " planner_raw_edge_validation_checks=" << planner.raw_edge_validation_checks
         << " planner_adaptive_edge_queries=" << planner.adaptive_edge_queries
         << " planner_adaptive_edges_in_extracted_path="
         << planner.adaptive_edges_in_extracted_path
         << " planner_maximum_queried_lattice_level="
         << planner.maximum_queried_lattice_level
         << " planner_execution_time_search_expansions="
         << planner.execution_time_search_expansions
         << " planner_execution_time_search_records="
         << planner.execution_time_search_records
         << " planner_execution_time_search_open_entries="
         << planner.execution_time_search_open_entries
         << " planner_path_length_m=" << planner.path_length_m
         << " planner_remaining_goal_distance_m=" << planner.remaining_goal_distance_m
         << " planner_execution_time_search_objective_s="
         << planner.execution_time_search_objective_s
         << " planner_estimated_execution_time_s=" << planner.estimated_execution_time_s
         << " planner_estimated_translation_time_s="
         << planner.estimated_translation_time_s
         << " planner_estimated_stationary_turn_time_s="
         << planner.estimated_stationary_turn_time_s
         << " planner_world_update_ms=" << planner.world_update_ms
         << " planner_search_ms=" << planner.search_ms;
  return fields.str();
}

[[nodiscard]] inline std::string
persistentPlannerJsonFields(const ProductionPersistentPlannerTelemetry3D& planner) {
  std::ostringstream fields;
  fields << ",\"planner\":\"persistent_dstar_lite_3d\""
         << ",\"planner_invoked\":" << (planner.invoked ? "true" : "false")
         << ",\"planner_input\":\"" << plannerInputStatus3DName(planner.input_status)
         << '"' << ",\"planner_progress\":\"" << searchProgress3DName(planner.progress)
         << '"' << ",\"planner_candidate_published\":"
         << (planner.executable ? "true" : "false")
         << ",\"planner_incumbent_available\":"
         << (planner.incumbent_available ? "true" : "false")
         << ",\"planner_search_state_reused\":"
         << (planner.search_state_reused ? "true" : "false")
         << ",\"planner_occupied_world_unchanged\":"
         << (planner.occupied_world_unchanged ? "true" : "false")
         << ",\"planner_incumbent_retained\":"
         << (planner.incumbent_retained ? "true" : "false")
         << ",\"planner_execution_time_search_complete\":"
         << (planner.execution_time_search_complete ? "true" : "false")
         << ",\"planner_mission_epoch\":" << planner.mission_epoch
         << ",\"planner_planned_on_revision\":" << planner.planned_on_revision
         << ",\"planner_occupied_fingerprint\":" << planner.occupied_fingerprint
         << ",\"planner_search_generation\":" << planner.search_generation
         << ",\"planner_repair_generation\":" << planner.repair_generation
         << ",\"planner_expansions\":" << planner.expansions
         << ",\"planner_changed_occupied_voxels\":" << planner.changed_occupied_voxels
         << ",\"planner_affected_lattice_states\":" << planner.affected_lattice_states
         << ",\"planner_repair_lattice_states_processed\":"
         << planner.repair_lattice_states_processed
         << ",\"planner_repair_lattice_states_pending\":"
         << planner.repair_lattice_states_pending << ",\"planner_repair_pending\":"
         << (planner.repair_pending ? "true" : "false")
         << ",\"planner_feasibility_attempted\":"
         << (planner.feasibility_attempted ? "true" : "false")
         << ",\"planner_feasibility_route_found\":"
         << (planner.feasibility_route_found ? "true" : "false")
         << ",\"planner_feasibility_expansions\":" << planner.feasibility_expansions
         << ",\"planner_records\":" << planner.records
         << ",\"planner_open_entries\":" << planner.open_entries
         << ",\"planner_shortcut_checks\":" << planner.shortcut_checks
         << ",\"planner_shortcuts_applied\":" << planner.shortcuts_applied
         << ",\"planner_lattice_edge_queries\":" << planner.lattice_edge_queries
         << ",\"planner_raw_edge_validation_checks\":"
         << planner.raw_edge_validation_checks
         << ",\"planner_adaptive_edge_queries\":" << planner.adaptive_edge_queries
         << ",\"planner_adaptive_edges_in_extracted_path\":"
         << planner.adaptive_edges_in_extracted_path
         << ",\"planner_maximum_queried_lattice_level\":"
         << planner.maximum_queried_lattice_level
         << ",\"planner_execution_time_search_expansions\":"
         << planner.execution_time_search_expansions
         << ",\"planner_execution_time_search_records\":"
         << planner.execution_time_search_records
         << ",\"planner_execution_time_search_open_entries\":"
         << planner.execution_time_search_open_entries
         << ",\"planner_path_length_m\":" << planner.path_length_m
         << ",\"planner_remaining_goal_distance_m\":"
         << planner.remaining_goal_distance_m
         << ",\"planner_execution_time_search_objective_s\":"
         << planner.execution_time_search_objective_s
         << ",\"planner_estimated_execution_time_s\":"
         << planner.estimated_execution_time_s
         << ",\"planner_estimated_translation_time_s\":"
         << planner.estimated_translation_time_s
         << ",\"planner_estimated_stationary_turn_time_s\":"
         << planner.estimated_stationary_turn_time_s
         << ",\"planner_world_update_ms\":" << planner.world_update_ms
         << ",\"planner_search_ms\":" << planner.search_ms;
  return fields.str();
}

[[nodiscard]] inline std::string
certifiedRouteReserveInfoFields(const RouteAdmissionReport3D& admission) {
  const CertifiedRouteReserveAssessment3D& reserve = admission.certified_reserve;
  std::ostringstream fields;
  fields << " certified_route_reserve="
         << certifiedRouteReserveStatus3DName(reserve.status)
         << " certified_route_reserve_available_m=" << reserve.available_m
         << " certified_route_reserve_required_m=" << reserve.required_m
         << " certified_route_reserve_shortfall_m=" << reserve.shortfall_m;
  return fields.str();
}

[[nodiscard]] inline std::string
certifiedRouteReserveJsonFields(const RouteAdmissionReport3D& admission) {
  const CertifiedRouteReserveAssessment3D& reserve = admission.certified_reserve;
  std::ostringstream fields;
  fields << ",\"certified_route_reserve\":\""
         << certifiedRouteReserveStatus3DName(reserve.status) << '"'
         << ",\"certified_route_reserve_available_m\":" << reserve.available_m
         << ",\"certified_route_reserve_required_m\":" << reserve.required_m
         << ",\"certified_route_reserve_shortfall_m\":" << reserve.shortfall_m;
  return fields.str();
}

[[nodiscard]] inline std::string
trackingErrorTubeInfoFields(const CertifiedRouteSuffix3D* const execution_route) {
  const TrackingErrorTubeProfile3D* const tube =
      execution_route != nullptr && execution_route->geometry != nullptr
          ? execution_route->geometry->tracking_error_tube.get()
          : nullptr;
  std::ostringstream fields;
  fields << " tracking_tube_obstacle_evidence="
         << (tube != nullptr && tube->obstacle_evidence_available ? "true" : "false")
         << " tracking_tube_minimum_speed_limit_mps="
         << (tube != nullptr ? tube->minimum_speed_limit_mps : 0.0)
         << " tracking_tube_maximum_error_m="
         << (tube != nullptr ? tube->maximum_tracking_error_m : 0.0)
         << " tracking_tube_constrained_segments="
         << (tube != nullptr ? tube->constrained_segment_count : 0U);
  return fields.str();
}

[[nodiscard]] inline std::string
trackingErrorTubeJsonFields(const CertifiedRouteSuffix3D* const execution_route) {
  const TrackingErrorTubeProfile3D* const tube =
      execution_route != nullptr && execution_route->geometry != nullptr
          ? execution_route->geometry->tracking_error_tube.get()
          : nullptr;
  std::ostringstream fields;
  fields << ",\"tracking_tube_obstacle_evidence\":"
         << (tube != nullptr && tube->obstacle_evidence_available ? "true" : "false")
         << ",\"tracking_tube_minimum_speed_limit_mps\":"
         << (tube != nullptr ? tube->minimum_speed_limit_mps : 0.0)
         << ",\"tracking_tube_maximum_error_m\":"
         << (tube != nullptr ? tube->maximum_tracking_error_m : 0.0)
         << ",\"tracking_tube_constrained_segments\":"
         << (tube != nullptr ? tube->constrained_segment_count : 0U);
  return fields.str();
}

} // namespace

// The tick's derived values the diagnostics' writers read: built once a tick
// by the diagnostics' process, read by the file record's writer in its own source.
struct DiagnosticsTickView {
  const ProductionMppiDiagnosticsSnapshot& snapshot;
  const mppi::MppiTickInput& input;
  const mppi::MppiTickResult& result;
  double actual_speed_mps;
  const mppi::State& commanded_state;
  double commanded_speed_mps;
  const WorldSnapshot3D& world;
  const ProductionRouteActivationResult3D& route_pipeline;
  const MaterializedRoute3D& route_candidate;
  const ProductionRoutePipelineTelemetry3D& route_telemetry;
  const ProductionRouteMaterializationTelemetry3D& materialization_telemetry;
  const ProductionPersistentPlannerTelemetry3D& planner_telemetry;
  const RouteAdmissionReport3D& admission;
  const CertifiedRouteSuffix3D* execution_route;
  const ProductionMppiStability& stability;
  const ProductionMppiPredictionError& prediction;
  const MppiLivenessResult& liveness;
  const MppiSpeedPolicyResult& speed_policy;
  const SensorBrakingAssessment3D& sensor_braking;
  const ConstrainedRouteObservation& route_constraint;
  ProductionMppiPlanningState planning_state;
  std::string_view target_source;
  double rviz_ms;
  std::int64_t now_ns;
};

} // namespace drone_city_nav

#pragma once

#include "drone_city_nav/mppi/mppi_config.hpp"
#include "drone_city_nav/mppi/mppi_post_update_classification.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace drone_city_nav::mppi {

struct EsdfSnapshot {
  EsdfGrid grid{};
  std::span<const float> distances_m;
  std::uint64_t revision{0U};
  std::span<const EsdfDirtyRegion> dirty_regions{};
};

struct RouteReference {
  std::shared_ptr<const std::vector<RouteSample3D>> points;
  std::uint64_t generation{0U};
  float initial_station_m{0.0F};
  std::optional<float> terminal_cross_track_tolerance_m{};
};

// What the gaze policy decided for the first step of the horizon: which rule
// named the heading, and the heading it named. Diagnostics only; the yaw
// controls carry the decision itself.
enum class GazeRule : std::uint8_t {
  kNone,
  kMotion,
  kRest,
  kSurvey,
  kBody,
  // At rest off a route a blind vehicle is held from: a way out of the
  // blindness, never the heading of an arrival (K126).
  kHeld,
};

// Where a body the memory read and no longer shows stood (specification K87):
// the heading turns to it, so that a scan looks at the place.
struct GazePlace {
  float x{0.0F};
  float y{0.0F};
};

struct GazeDecision {
  GazeRule rule{GazeRule::kNone};
  float target_yaw_rad{0.0F};
};

[[nodiscard]] inline const char* gazeRuleName(const GazeRule rule) noexcept {
  switch (rule) {
    case GazeRule::kNone:
      return "none";
    case GazeRule::kMotion:
      return "motion";
    case GazeRule::kRest:
      return "rest";
    case GazeRule::kSurvey:
      return "survey";
    case GazeRule::kBody:
      return "body";
    case GazeRule::kHeld:
      return "held";
  }
  return "unknown";
}

enum class DeterministicCandidateKind : std::uint8_t {
  kDisabled,
  kTargetDirectedReacquisition,
  kRouteDirectedCruise,
};

struct MppiTickInput {
  State initial_state{};
  State target{};
  std::uint64_t pose_revision{0U};
  std::uint64_t obstacle_revision{0U};
  std::uint64_t expected_esdf_revision{0U};
  std::int64_t planning_stamp_ns{0};
  std::optional<Control> previous_applied_control;
  std::uint64_t nominal_reseed_generation{0U};
  float reference_speed_mps{-1.0F};
  std::optional<RouteReference> route;
  // The route a blind vehicle is held off: nothing follows it, and the gaze
  // at rest turns to where it leaves.
  std::optional<RouteReference> held_route;
  std::optional<GazePlace> gaze_place;
  std::vector<DynamicAircraftTrajectory> dynamic_aircraft;
  std::optional<DynamicAircraftCostPolicy> dynamic_aircraft_cost_policy{};
  std::optional<CooperativeManeuverPreference> cooperative_maneuver;
  std::optional<CooperativeSeparationAcquisition> cooperative_acquisition;
  std::optional<std::size_t> active_rollouts;
  DeterministicCandidateKind deterministic_candidate{
      DeterministicCandidateKind::kDisabled};
  bool prefer_route_directed_candidate{false};
  // Liveness recovery: the certified route candidate replaces the weighted
  // update regardless of its cost to break a stationary fixed point.
  bool force_route_directed_candidate{false};
  bool cooperative_avoidance_active{false};
};

[[nodiscard]] inline bool
mppiEsdfRevisionMatches(const std::uint64_t expected_revision,
                        const std::uint64_t active_revision) noexcept {
  return expected_revision == 0U || expected_revision == active_revision;
}

[[nodiscard]] inline std::size_t
resolveMppiActiveRollouts(const std::size_t capacity,
                          const std::optional<std::size_t> requested) {
  const std::size_t active = requested.value_or(capacity);
  if (capacity == 0U || active == 0U || active > capacity) {
    throw std::invalid_argument{"active MPPI rollout count exceeds capacity"};
  }
  return active;
}

struct MppiStageTimings {
  double noise_generation_ms{0.0};
  double rollout_simulation_ms{0.0};
  double risk_reduction_ms{0.0};
  double weight_calculation_ms{0.0};
  double control_update_ms{0.0};
  double warm_start_ms{0.0};
  double gpu_total_ms{0.0};
  double repair_validation_ms{0.0};
  double post_update_evaluation_ms{0.0};
  double host_total_ms{0.0};
  double horizon_reconstruction_ms{0.0};
};

enum class MppiPostUpdateRepair : std::uint8_t {
  kNotRequired,
  kBacktracked,
  kBestFeasibleRollout,
  kDeterministicCandidate,
  kFailed,
};

[[nodiscard]] inline const char*
mppiPostUpdateRepairName(const MppiPostUpdateRepair repair) noexcept {
  switch (repair) {
    case MppiPostUpdateRepair::kNotRequired:
      return "not_required";
    case MppiPostUpdateRepair::kBacktracked:
      return "backtracked";
    case MppiPostUpdateRepair::kBestFeasibleRollout:
      return "best_feasible_rollout";
    case MppiPostUpdateRepair::kDeterministicCandidate:
      return "deterministic_candidate";
    case MppiPostUpdateRepair::kFailed:
      return "failed";
  }
  return "unknown";
}

enum class MppiControlSelection : std::uint8_t {
  kWeightedUpdate,
  kRouteDirectedCandidate,
};

[[nodiscard]] inline const char*
mppiControlSelectionName(const MppiControlSelection selection) noexcept {
  switch (selection) {
    case MppiControlSelection::kWeightedUpdate:
      return "weighted_update";
    case MppiControlSelection::kRouteDirectedCandidate:
      return "route_directed_candidate";
  }
  return "unknown";
}

struct MppiTickResult {
  std::vector<State> horizon;
  std::vector<Control> controls;
  GazeDecision gaze{};
  MppiFeasibilityContract feasibility_contract{};
  MppiPostUpdateClassificationResult post_update_classification{};
  MppiControlSelection control_selection{MppiControlSelection::kWeightedUpdate};
  float effective_temperature{0.0F};
  // Effective sample size as a share of the feasible population: the fraction
  // of rollouts that actually carried weight in the update.
  float effective_sample_fraction{0.0F};
  float route_directed_candidate_cost_excess{0.0F};
  // Exposure and clearance of the route-directed candidate rollout itself,
  // so a rejected candidate names what the executor objected to.
  float route_directed_candidate_critical_exposure_m{0.0F};
  float route_directed_candidate_minimum_clearance_m{0.0F};
  // The decision itemised: the weighted terms of the selected sequence and of
  // the route-directed candidate, from the kernel that ranked the population.
  RolloutCostTerms selected_cost_terms{};
  RolloutCostTerms route_directed_candidate_cost_terms{};
  bool route_directed_candidate_cost_terms_available{false};
  // Every rollout intersected raw occupancy in the sampler, so the body gate
  // was lifted for this update and the raw validators decide alone.
  bool collision_gate_lifted{false};
  MppiPostUpdateRepair post_update_repair{MppiPostUpdateRepair::kNotRequired};
  float post_update_backtrack_ratio{1.0F};
  RiskTier selected_tier{RiskTier::kCollision};
  bool altitude_envelope_violation{false};
  bool route_terminal_cross_track_violation{false};
  float terminal_route_cross_track_m{-1.0F};
  std::size_t route_terminal_arrival_shaping_attempts{0U};
  std::size_t route_terminal_nominal_prefix_control_count{0U};
  float critical_exposure_m{0.0F};
  float planning_exposure_m{0.0F};
  float obstacle_approach_m2_s{0.0F};
  float minimum_esdf_distance_m{0.0F};
  float head_progress_m{0.0F};
  float terminal_progress_m{0.0F};
  float route_progress_integral_m_s{0.0F};
  float minimum_peer_separation_m{0.0F};
  float peer_separation_cost{0.0F};
  float dynamic_aircraft_anticipation_cost{0.0F};
  float dynamic_aircraft_survival_cost{0.0F};
  float dynamic_aircraft_survival_cost_ratio{0.0F};
  float maximum_acceleration_mps2{0.0F};
  float maximum_jerk_mps3{0.0F};
  float first_control_delta{0.0F};
  double warm_start_shift_s{0.0};
  bool nominal_reseeded{false};
  bool target_directed_candidate_injected{false};
  bool target_directed_candidate_device_feasible{false};
  bool target_directed_candidate_best_feasible{false};
  float target_directed_candidate_weight{0.0F};
  bool route_directed_candidate_injected{false};
  bool route_directed_candidate_device_feasible{false};
  bool route_directed_candidate_best_feasible{false};
  float route_directed_candidate_weight{0.0F};
  std::uint64_t route_directed_candidate_generation{0U};
  bool cooperative_acquisition_reseeded{false};
  bool cooperative_release_reseeded{false};
  bool cooperative_acquisition_available{false};
  bool cooperative_acquisition_positive_progress{false};
  bool cooperative_acquisition_backward_fallback{false};
  std::size_t cooperative_acquisition_candidate_index{0U};
  float cooperative_acquisition_head_progress_m{0.0F};
  float cooperative_acquisition_terminal_progress_m{0.0F};
  float cooperative_acquisition_separation_gain_m{0.0F};
  bool cooperative_candidates_injected{false};
  std::size_t dynamic_aircraft_count{0U};
  std::uint64_t esdf_revision{0U};
  std::size_t active_rollouts{0U};
  MppiStageTimings timings{};
};

struct EsdfUploadResult {
  bool accepted{false};
  double upload_ms{0.0};
  std::uint64_t revision{0U};
};

// The engine's interface, one for every backend (roadmap item 28): the CUDA
// engine below, the CPU engine (`mppi_cpu_engine.hpp`), the Vulkan engine
// (`mppi_vulkan_engine.hpp`).
class MppiEngine {
public:
  virtual ~MppiEngine() = default;
  [[nodiscard]] virtual EsdfUploadResult updateEsdf(const EsdfSnapshot& snapshot) = 0;
  [[nodiscard]] virtual MppiTickResult plan(const MppiTickInput& input) = 0;
  [[nodiscard]] virtual std::size_t allocatedBytes() const noexcept = 0;
  [[nodiscard]] virtual bool ready() const noexcept = 0;

protected:
  MppiEngine() = default;
  MppiEngine(const MppiEngine&) = default;
  MppiEngine& operator=(const MppiEngine&) = default;
  MppiEngine(MppiEngine&&) = default;
  MppiEngine& operator=(MppiEngine&&) = default;
};

enum class MppiEngineKind : std::uint8_t {
  kCuda,
  kCpu,
  kVulkan,
};

[[nodiscard]] inline const char*
mppiEngineKindName(const MppiEngineKind kind) noexcept {
  switch (kind) {
    case MppiEngineKind::kCuda:
      return "cuda";
    case MppiEngineKind::kCpu:
      return "cpu";
    case MppiEngineKind::kVulkan:
      return "vulkan";
  }
  return "unknown";
}

[[nodiscard]] inline std::optional<MppiEngineKind>
parseMppiEngineKind(const std::string_view name) noexcept {
  if (name == "cuda") {
    return MppiEngineKind::kCuda;
  }
  if (name == "cpu") {
    return MppiEngineKind::kCpu;
  }
  if (name == "vulkan") {
    return MppiEngineKind::kVulkan;
  }
  return std::nullopt;
}

// The local planner: model predictive path integral control (MPPI), a
// sampling-based model predictive controller on the GPU, rolling out control
// sequences against the ESDF for obstacle avoidance.
class MppiCudaEngine final : public MppiEngine {
public:
  explicit MppiCudaEngine(BenchmarkConfig config);
  ~MppiCudaEngine() override;

  MppiCudaEngine(const MppiCudaEngine&) = delete;
  MppiCudaEngine& operator=(const MppiCudaEngine&) = delete;
  MppiCudaEngine(MppiCudaEngine&&) noexcept;
  MppiCudaEngine& operator=(MppiCudaEngine&&) noexcept;

  [[nodiscard]] EsdfUploadResult updateEsdf(const EsdfSnapshot& snapshot) override;
  [[nodiscard]] MppiTickResult plan(const MppiTickInput& input) override;
  [[nodiscard]] std::size_t allocatedBytes() const noexcept override;
  [[nodiscard]] bool ready() const noexcept override;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace drone_city_nav::mppi

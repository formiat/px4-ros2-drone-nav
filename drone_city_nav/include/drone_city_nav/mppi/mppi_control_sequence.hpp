#pragma once

#include "drone_city_nav/mppi/mppi_config.hpp"
#include "drone_city_nav/mppi/mppi_engine.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace drone_city_nav::mppi {

inline constexpr std::size_t kCooperativeManeuverCandidateCount{6U};
inline constexpr std::size_t kCooperativeAcquisitionCandidateCount{6U};

[[nodiscard]] Control interpolateControl(const Control& first, const Control& second,
                                         float ratio) noexcept;

[[nodiscard]] std::vector<Control>
shiftControlSequence(std::span<const Control> controls, float dt_s, double elapsed_s);

void limitControlSequence(std::span<Control> controls, const DynamicsConfig& dynamics,
                          Control previous_applied_control,
                          float first_control_interval_s) noexcept;

[[nodiscard]] std::vector<Control> buildGuideDirectedNominalSeed(
    const State& initial, const State& target, std::span<const RouteSample3D> route,
    float initial_route_station_m, float reference_speed_mps,
    const DynamicsConfig& dynamics, std::size_t steps, Control previous_applied_control,
    const StoppingCapability& stopping_capability = {});

[[nodiscard]] std::vector<Control> buildFiniteRouteDirectedSeed(
    const State& initial, const State& target, std::span<const RouteSample3D> route,
    float initial_route_station_m, float reference_speed_mps,
    const DynamicsConfig& dynamics, std::size_t steps, Control previous_applied_control,
    const StoppingCapability& stopping_capability = {});

[[nodiscard]] std::vector<Control> buildCooperativeSeparationAcquisitionCandidates(
    const State& initial, const State& target, std::span<const RouteSample3D> route,
    float initial_route_station_m, float reference_speed_mps,
    const CooperativeSeparationAcquisition& acquisition, const DynamicsConfig& dynamics,
    const CooperativeConfig& cooperative, std::size_t steps,
    Control previous_applied_control, float first_control_interval_s,
    const StoppingCapability& stopping_capability);

[[nodiscard]] std::vector<Control> buildCooperativeManeuverCandidates(
    const State& initial, const State& target, std::span<const Control> nominal,
    const DynamicsConfig& dynamics, const CooperativeConfig& cooperative,
    Control previous_applied_control, float first_control_interval_s);

[[nodiscard]] std::optional<float>
projectForwardRouteStation(std::span<const RouteSample3D> route, const State& state,
                           float minimum_station_m) noexcept;

[[nodiscard]] RiskTier maximumRequiredRiskTier(std::span<const RouteSample3D> route,
                                               float begin_station_m,
                                               float end_station_m) noexcept;

// The gaze of a vehicle whose sensor looks forward: the yaw channel of
// `controls` is rewritten so that the heading follows the horizontal direction
// the horizon moves in over `lookahead_s`, as fast as the yaw dynamics allow
// and arriving without overshoot, and the yaw states of `horizon` are
// re-integrated to match. Where the horizon moves less than
// `minimum_displacement_m` over the lookahead the motion names no direction:
// the heading turns to `rest_heading_rad`, where the route leaves; where there
// is none and the horizon climbs or descends, it turns at
// `survey_yaw_rate_radps` to sweep the walls it passes (zero holds it), and is
// held otherwise. The translation is untouched: the yaw channel does not act
// on it. Returns the decision taken at the first step, for diagnostics.
// The place of an unseen body to look at, with the gaze's two angles for it
// (MppiConfig::gaze_body_frame_half_rad, gaze_body_turn_rad).
struct GazeBodyLook {
  GazePlace place{};
  float frame_half_rad{0.0F};
  float turn_rad{0.0F};
};

GazeDecision applyGazeYawControls(std::span<Control> controls, std::span<State> horizon,
                                  const DynamicsConfig& dynamics, float lookahead_s,
                                  float minimum_displacement_m,
                                  std::optional<float> rest_heading_rad,
                                  float survey_yaw_rate_radps,
                                  const std::optional<GazeBodyLook>& body_look);

// The heading of the route where the vehicle stands on it: what a vehicle at
// rest has to face before the speed law lets it leave along a route it has
// not looked along. Absent where the tangent's horizontal share is below
// `minimum_horizontal_share`.
[[nodiscard]] std::optional<float>
gazeRestHeading(const std::optional<RouteReference>& route,
                float minimum_horizontal_share);

// The heading a vehicle at rest faces: the place of a body it has not looked
// at (K87), and with none where its route leaves, the one it follows or the
// one it is held off.
[[nodiscard]] std::optional<float> gazeRestHeading(const MppiTickInput& input,
                                                   float minimum_horizontal_share);

// The rule that heading is named by.
[[nodiscard]] GazeRule gazeRestRule(const MppiTickInput& input) noexcept;

} // namespace drone_city_nav::mppi

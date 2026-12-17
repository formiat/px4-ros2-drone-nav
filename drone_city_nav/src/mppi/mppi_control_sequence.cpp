#include "drone_city_nav/mppi/mppi_control_sequence.hpp"

#include "drone_city_nav/mppi/mppi_control_limits.hpp"
#include "drone_city_nav/mppi/mppi_finite_horizon.hpp"
#include "drone_city_nav/mppi/mppi_reference.hpp"
#include "drone_city_nav/mppi/mppi_route_projection.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <ranges>
#include <stdexcept>

namespace drone_city_nav::mppi {
namespace {

inline constexpr float kRouteCrossTrackVelocityGainPerSecond{1.0F};

[[nodiscard]] float clampMagnitude(const float value, const float limit) noexcept {
  return std::clamp(value, -limit, limit);
}

void clampHorizontal(float& x, float& y, const float limit) noexcept {
  const float magnitude = std::hypot(x, y);
  if (magnitude > limit && magnitude > 0.0F) {
    const float scale = limit / magnitude;
    x *= scale;
    y *= scale;
  }
}

void clampTranslational(float& x, float& y, float& z, const float limit) noexcept {
  const float magnitude = std::hypot(std::hypot(x, y), z);
  if (magnitude > limit && magnitude > 0.0F) {
    const float scale = limit / magnitude;
    x *= scale;
    y *= scale;
    z *= scale;
  }
}

struct RouteSample {
  float x_m{0.0F};
  float y_m{0.0F};
  float z_m{0.0F};
  float tangent_x{1.0F};
  float tangent_y{0.0F};
  float tangent_z{0.0F};
  float station_m{0.0F};
  bool valid{false};
};

[[nodiscard]] RouteSample sampleRoute(const std::span<const RouteSample3D> route,
                                      const float requested_station_m) noexcept {
  if (route.size() < 2U) {
    return {};
  }
  const float station_m =
      std::clamp(requested_station_m, route.front().station_m, route.back().station_m);
  for (std::size_t index = 0U; index + 1U < route.size(); ++index) {
    const RouteSample3D& first = route[index];
    const RouteSample3D& second = route[index + 1U];
    if (station_m > second.station_m && index + 2U < route.size()) {
      continue;
    }
    const float dx = second.x_m - first.x_m;
    const float dy = second.y_m - first.y_m;
    const float dz = second.z_m - first.z_m;
    const float length_m = std::hypot(std::hypot(dx, dy), dz);
    if (!(length_m > 1.0e-5F)) {
      continue;
    }
    const float station_length_m = second.station_m - first.station_m;
    const float ratio =
        station_length_m > 1.0e-5F
            ? std::clamp((station_m - first.station_m) / station_length_m, 0.0F, 1.0F)
            : 0.0F;
    return RouteSample{
        .x_m = std::lerp(first.x_m, second.x_m, ratio),
        .y_m = std::lerp(first.y_m, second.y_m, ratio),
        .z_m = std::lerp(first.z_m, second.z_m, ratio),
        .tangent_x = dx / length_m,
        .tangent_y = dy / length_m,
        .tangent_z = dz / length_m,
        .station_m = station_m,
        .valid = true,
    };
  }
  return {};
}

[[nodiscard]] float
routeStoppingAcceleration(const RouteSample& sample,
                          const StoppingCapability& stopping_capability) noexcept {
  const float horizontal_component = std::hypot(sample.tangent_x, sample.tangent_y);
  const float vertical_component = std::abs(sample.tangent_z);
  float limit = std::numeric_limits<float>::infinity();
  if (horizontal_component > 1.0e-5F) {
    limit = std::min(limit,
                     static_cast<float>(
                         stopping_capability.guaranteed_horizontal_deceleration_mps2) /
                         horizontal_component);
  }
  if (vertical_component > 1.0e-5F) {
    limit = std::min(
        limit,
        static_cast<float>(stopping_capability.guaranteed_vertical_deceleration_mps2) /
            vertical_component);
  }
  return std::isfinite(limit) ? limit : 0.0F;
}

[[nodiscard]] float
finiteRouteSpeedLimit(const float remaining_station_m, const RouteSample& sample,
                      const StoppingCapability& stopping_capability) noexcept {
  const float deceleration_mps2 =
      routeStoppingAcceleration(sample, stopping_capability);
  if (!(remaining_station_m > 0.0F) || !(deceleration_mps2 > 0.0F)) {
    return 0.0F;
  }
  const float latency_s =
      static_cast<float>(std::max(0.0, stopping_capability.reaction_latency_s));
  const float latency_velocity_mps = deceleration_mps2 * latency_s;
  return std::max(0.0F, std::sqrt(latency_velocity_mps * latency_velocity_mps +
                                  2.0F * deceleration_mps2 * remaining_station_m) -
                            latency_velocity_mps);
}

} // namespace

Control interpolateControl(const Control& first, const Control& second,
                           const float ratio) noexcept {
  const float clamped = std::clamp(ratio, 0.0F, 1.0F);
  return Control{
      .ax = std::lerp(first.ax, second.ax, clamped),
      .ay = std::lerp(first.ay, second.ay, clamped),
      .az = std::lerp(first.az, second.az, clamped),
      .yaw_accel = std::lerp(first.yaw_accel, second.yaw_accel, clamped),
  };
}

std::vector<Control> shiftControlSequence(const std::span<const Control> controls,
                                          const float dt_s, const double elapsed_s) {
  if (!(dt_s > 0.0F) || !std::isfinite(dt_s) || !std::isfinite(elapsed_s) ||
      elapsed_s < 0.0) {
    throw std::invalid_argument{"invalid MPPI control sequence timing"};
  }
  if (controls.empty()) {
    return {};
  }
  // Elapsed time beyond the horizon holds the last planned control rather than
  // dropping to zero acceleration: the tail of a converged sequence is the best
  // available continuation, and a zero fill would restart the sampler from a
  // coast-to-stop guess after every long tick.
  const double offset_steps = elapsed_s / static_cast<double>(dt_s);
  std::vector<Control> shifted;
  shifted.reserve(controls.size());
  const std::size_t last = controls.size() - 1U;
  for (std::size_t index = 0U; index < controls.size(); ++index) {
    const double source = static_cast<double>(index) + offset_steps;
    if (source >= static_cast<double>(last)) {
      shifted.push_back(controls[last]);
      continue;
    }
    const std::size_t lower = static_cast<std::size_t>(std::floor(source));
    const std::size_t upper = lower + 1U;
    shifted.push_back(
        interpolateControl(controls[lower], controls[upper],
                           static_cast<float>(source - static_cast<double>(lower))));
  }
  return shifted;
}

void limitControlSequence(const std::span<Control> controls,
                          const DynamicsConfig& dynamics,
                          const Control previous_applied_control,
                          const float first_control_interval_s) noexcept {
  Control previous = previous_applied_control;
  for (std::size_t step = 0U; step < controls.size(); ++step) {
    const float interval_s = step == 0U ? first_control_interval_s : dynamics.dt_s;
    Control& control = controls[step];
    control = limitMotionControlStep3D(control, previous, dynamics, interval_s);
    previous = control;
  }
}

namespace {

std::vector<Control> buildGuideDirectedSeed(
    const State& initial, const State& target,
    const std::span<const RouteSample3D> route, const float initial_route_station_m,
    const float reference_speed_mps, const DynamicsConfig& dynamics,
    const std::size_t steps, const Control previous_applied_control,
    const StoppingCapability& stopping_capability,
    const std::optional<float> terminal_route_station_m = std::nullopt) {
  std::vector<Control> seed(steps);
  const float dx = target.x - initial.x;
  const float dy = target.y - initial.y;
  const float distance = std::hypot(dx, dy);
  const float direction_x = distance > 1.0e-3F ? dx / distance : 0.0F;
  const float direction_y = distance > 1.0e-3F ? dy / distance : 0.0F;
  const float requested_speed_mps =
      std::max(0.0F, std::isfinite(reference_speed_mps) ? reference_speed_mps : 0.0F);
  State predicted = initial;
  Control previous = previous_applied_control;
  float route_target_station_m = initial_route_station_m;
  float route_projection_station_m = initial_route_station_m;
  const float route_limit_station_m =
      route.size() >= 2U
          ? std::clamp(terminal_route_station_m.value_or(route.back().station_m),
                       route.front().station_m, route.back().station_m)
          : 0.0F;
  for (std::size_t index = 0U; index < steps; ++index) {
    if (route.size() >= 2U) {
      const MppiRouteProjection3D projection =
          projectOntoMppiRoute3D(predicted, route, route_projection_station_m);
      if (projection.valid) {
        route_projection_station_m =
            std::min(projection.station_m, route_limit_station_m);
      }
    }
    const RouteSample current_route_sample =
        sampleRoute(route, route_projection_station_m);
    const float route_speed_mps =
        current_route_sample.valid
            ? std::min(
                  requested_speed_mps,
                  finiteRouteSpeedLimit(std::max(0.0F, route_limit_station_m -
                                                           route_projection_station_m),
                                        current_route_sample, stopping_capability))
            : requested_speed_mps;
    route_target_station_m =
        current_route_sample.valid
            ? std::min(route_limit_station_m,
                       std::max(route_target_station_m, route_projection_station_m) +
                           route_speed_mps * dynamics.dt_s)
            : route_target_station_m;
    const RouteSample route_sample = sampleRoute(route, route_target_station_m);
    const float tangent_x = route_sample.valid ? route_sample.tangent_x : direction_x;
    const float tangent_y = route_sample.valid ? route_sample.tangent_y : direction_y;
    const float position_error_x =
        (route_sample.valid ? route_sample.x_m : target.x) - predicted.x;
    const float position_error_y =
        (route_sample.valid ? route_sample.y_m : target.y) - predicted.y;
    const float desired_z = route_sample.valid ? route_sample.z_m : target.z;
    const float desired_vx = route_speed_mps * tangent_x;
    float desired_vy = route_speed_mps * tangent_y;
    float desired_vz =
        route_speed_mps * (route_sample.valid ? route_sample.tangent_z : 0.0F);
    float route_desired_vx = desired_vx;
    if (route_sample.valid) {
      const float tangent_error_m = position_error_x * route_sample.tangent_x +
                                    position_error_y * route_sample.tangent_y +
                                    (desired_z - predicted.z) * route_sample.tangent_z;
      route_desired_vx += kRouteCrossTrackVelocityGainPerSecond *
                          (position_error_x - tangent_error_m * route_sample.tangent_x);
      desired_vy += kRouteCrossTrackVelocityGainPerSecond *
                    (position_error_y - tangent_error_m * route_sample.tangent_y);
      desired_vz +=
          kRouteCrossTrackVelocityGainPerSecond *
          ((desired_z - predicted.z) - tangent_error_m * route_sample.tangent_z);
      clampHorizontal(
          route_desired_vx, desired_vy,
          std::min(requested_speed_mps, dynamics.maximum_horizontal_speed_mps));
      desired_vz =
          clampMagnitude(desired_vz, std::min(requested_speed_mps,
                                              dynamics.maximum_vertical_speed_mps));
      clampTranslational(route_desired_vx, desired_vy, desired_vz,
                         std::min(requested_speed_mps, translationalSpeedLimitAlong3D(
                                                           dynamics, route_desired_vx,
                                                           desired_vy, desired_vz)));
    }
    const float route_velocity_gain =
        1.0F / std::max(dynamics.dt_s, std::numeric_limits<float>::epsilon());
    const float horizontal_velocity_gain =
        route_sample.valid ? route_velocity_gain : 0.8F;
    const float horizontal_position_gain = route_sample.valid ? 0.0F : 0.35F;
    const float vertical_velocity_gain =
        route_sample.valid ? route_velocity_gain : 0.5F;
    const float vertical_position_gain = route_sample.valid ? 0.0F : 0.8F;
    seed[index] = Control{
        .ax = horizontal_velocity_gain * (route_desired_vx - predicted.vx) +
              horizontal_position_gain * position_error_x,
        .ay = horizontal_velocity_gain * (desired_vy - predicted.vy) +
              horizontal_position_gain * position_error_y,
        .az = vertical_position_gain * (desired_z - predicted.z) +
              vertical_velocity_gain * (desired_vz - predicted.vz),
        .yaw_accel = 0.0F,
    };
    if (route_sample.valid && std::hypot(route_desired_vx, desired_vy) >=
                                  std::hypot(predicted.vx, predicted.vy)) {
      // The gain above asks the whole velocity error within one step. Under it
      // the seed ran at the acceleration limit until it had the velocity it
      // was given, the jerk limit took a^2 / 2j more to bring that
      // acceleration to nought, and the vehicle, whose acceleration answers a
      // control one reaction latency later, flew on meanwhile: a speed that
      // reached its reference passed it by 0.3 to 1.1 m/s and came back under
      // it, a cycle of 1 s (r4581: 3.35 m/s under a reference of 2.19, at a
      // turn 1.5 m short of a wall). The horizontal control is held to what
      // can still be taken away over the velocity error that is left,
      // a^2 / 2j + a T <= error; T holds twice the latency, the gain a loop
      // with that delay settles under without ringing. A seed that is given
      // less speed than it has brakes as before: held so, it would follow a
      // falling speed that much above it.
      const float error_mps =
          std::hypot(route_desired_vx - predicted.vx, desired_vy - predicted.vy);
      const float jerk_step_mps2 =
          dynamics.maximum_control_jerk_mps3 *
          (0.5F * dynamics.dt_s +
           2.0F * static_cast<float>(stopping_capability.reaction_latency_s));
      const float removable_mps2 =
          std::sqrt(jerk_step_mps2 * jerk_step_mps2 +
                    2.0F * dynamics.maximum_control_jerk_mps3 * error_mps) -
          jerk_step_mps2;
      const float asked_mps2 = std::hypot(seed[index].ax, seed[index].ay);
      if (asked_mps2 > removable_mps2) {
        seed[index].ax *= removable_mps2 / asked_mps2;
        seed[index].ay *= removable_mps2 / asked_mps2;
      }
    }
    limitControlSequence(std::span<Control>{&seed[index], 1U}, dynamics, previous,
                         dynamics.dt_s);
    previous = seed[index];
    predicted = integrateReference(predicted, seed[index], dynamics);
  }
  return seed;
}

// Time constant of the rest-settling gains once the connector's maneuver is
// over: gentle enough for the loop that flies them, firm enough to hold the
// terminal point against drag and drift. At 0.5 s the gains (24 /s^2 and 8 /s,
// a natural frequency of 4.9 rad/s) were stiffer than a loop that lags 0.25 to
// 0.40 s follows: under the jerk limit alone a return from 0.8 m did not
// settle within the horizon, and the goals were crossed two and three times
// (r3320). 1.5 s is 1.6 rad/s.
constexpr float kStraightConnectorSettleTimeS{1.5F};

// Shortest duration in which the cubic connector's peak acceleration
// (6 d / T^2 from rest), peak speed (1.5 d / T) and the deceleration of the
// current speed along the interval fit the dynamics; never longer than the
// horizon, so a distant terminal keeps the whole horizon as before, and for a
// vehicle already faster than the requested speed never longer than the cubic
// reaches its terminal without passing it (3 d / v).
[[nodiscard]] float straightConnectorDurationS(const State& initial,
                                               const RouteSample& terminal_route,
                                               const float reference_speed_mps,
                                               const DynamicsConfig& dynamics,
                                               const float horizon_duration_s) {
  // The distance is the vehicle's own to the terminal, not its projection's
  // onto the route: past a route's end the projection is the terminal itself,
  // the distance read nought and the maneuver was given the whole horizon, a
  // slack return under which a vehicle 0.8 m past its goal at 0.85 m/s drifted
  // to 3.3 m from it and stood there for 2.5 s (r3320).
  const float chord_length_m = std::hypot(
      std::hypot(terminal_route.x_m - initial.x, terminal_route.y_m - initial.y),
      terminal_route.z_m - initial.z);
  if (!(chord_length_m > 1.0e-3F)) {
    return horizon_duration_s;
  }
  const float direction_x = (terminal_route.x_m - initial.x) / chord_length_m;
  const float direction_y = (terminal_route.y_m - initial.y) / chord_length_m;
  const float direction_z = (terminal_route.z_m - initial.z) / chord_length_m;
  const float horizontal_component = std::hypot(direction_x, direction_y);
  const float vertical_component = std::abs(direction_z);
  float acceleration_limit_mps2 = std::numeric_limits<float>::infinity();
  if (horizontal_component > 1.0e-5F) {
    acceleration_limit_mps2 =
        std::min(acceleration_limit_mps2,
                 dynamics.maximum_horizontal_acceleration_mps2 / horizontal_component);
  }
  if (vertical_component > 1.0e-5F) {
    acceleration_limit_mps2 =
        std::min(acceleration_limit_mps2,
                 dynamics.maximum_vertical_acceleration_mps2 / vertical_component);
  }
  if (!std::isfinite(acceleration_limit_mps2) || !(acceleration_limit_mps2 > 0.0F)) {
    return horizon_duration_s;
  }
  const float speed_limit_mps = std::min(
      std::isfinite(reference_speed_mps) ? std::max(0.0F, reference_speed_mps) : 0.0F,
      dynamics.maximum_translational_speed_mps);
  const float acceleration_bound_s =
      std::sqrt(6.0F * chord_length_m / acceleration_limit_mps2);
  const float speed_bound_s = speed_limit_mps > 1.0e-3F
                                  ? 1.5F * chord_length_m / speed_limit_mps
                                  : horizon_duration_s;
  const float speed_along_mps =
      std::max(0.0F, initial.vx * direction_x + initial.vy * direction_y +
                         initial.vz * direction_z);
  const float stopping_bound_s = speed_along_mps / acceleration_limit_mps2;
  // A vehicle that carries more speed along the interval than the maneuver
  // asks for is given no longer than three distances over that speed: over a
  // longer duration the cubic runs past its terminal and comes back to it.
  // A goal 1 m ahead of a vehicle at 2 m/s under a reference near nought was
  // given the whole horizon, 4 s, and a path half a metre past the goal: the
  // goals of r3311 to r3318 were passed at 1.2 to 2.7 m/s and returned to.
  const float monotone_bound_s = speed_along_mps > 1.0e-3F
                                     ? 3.0F * chord_length_m / speed_along_mps
                                     : horizon_duration_s;
  return std::clamp(std::max({acceleration_bound_s, stopping_bound_s,
                              std::min(speed_bound_s, monotone_bound_s)}),
                    2.0F * dynamics.dt_s, horizon_duration_s);
}

std::vector<Control> buildStraightRouteTerminalRestSeed(
    const State& initial, const State& target,
    const std::span<const RouteSample3D> route, const float initial_route_station_m,
    const float reference_speed_mps, const DynamicsConfig& dynamics,
    const std::size_t steps, const Control previous_applied_control,
    const StoppingCapability& stopping_capability) {
  if (route.size() < 2U || steps == 0U) {
    return buildGuideDirectedSeed(initial, target, route, initial_route_station_m,
                                  reference_speed_mps, dynamics, steps,
                                  previous_applied_control, stopping_capability);
  }
  const MppiRouteProjection3D current_projection =
      projectOntoMppiRoute3D(initial, route, initial_route_station_m);
  // Certified progress is a conservative lower bound and can lag the physical
  // vehicle while its snapshot transition is being committed. Use that bound
  // to constrain projection, but start the local maneuver at the vehicle's
  // current route projection so a lagging ledger cannot command a backward
  // terminal stop.
  const float maneuver_begin_station_m =
      current_projection.valid ? current_projection.station_m : initial_route_station_m;
  const float horizon_duration_s = static_cast<float>(steps) * dynamics.dt_s;
  // A rest-to-rest finite maneuver has roughly half the cruise speed on average.
  const float terminal_station_m =
      std::min(route.back().station_m,
               maneuver_begin_station_m +
                   0.5F * std::max(0.0F, reference_speed_mps) * horizon_duration_s);
  const RouteSample initial_route = sampleRoute(route, maneuver_begin_station_m);
  const RouteSample terminal_route = sampleRoute(route, terminal_station_m);
  if (!initial_route.valid || !terminal_route.valid) {
    return buildGuideDirectedSeed(initial, target, route, maneuver_begin_station_m,
                                  reference_speed_mps, dynamics, steps,
                                  previous_applied_control, stopping_capability);
  }
  const float route_interval_m = terminal_route.station_m - initial_route.station_m;
  const float chord_length_m =
      std::hypot(std::hypot(terminal_route.x_m - initial_route.x_m,
                            terminal_route.y_m - initial_route.y_m),
                 terminal_route.z_m - initial_route.z_m);
  constexpr float kStraightRouteToleranceM{1.0e-3F};
  if (route_interval_m > chord_length_m + kStraightRouteToleranceM) {
    return buildGuideDirectedSeed(
        initial, target, route, maneuver_begin_station_m, reference_speed_mps, dynamics,
        steps, previous_applied_control, stopping_capability, terminal_station_m);
  }

  // The cubic rest-to-rest connector peaks at 6 d / T^2 of acceleration and
  // 1.5 d / T of speed over a maneuver of duration T. Solve the maneuver in
  // the shortest duration those peaks fit the dynamics and the requested
  // speed, and hold the terminal rest for the remainder of the horizon.
  // Stretching the maneuver over the whole horizon instead re-solves every
  // tick for "rest at the horizon end", so a vehicle near a route end would
  // creep toward it at ever smaller accelerations without reaching it.
  const float maneuver_duration_s = straightConnectorDurationS(
      initial, terminal_route, reference_speed_mps, dynamics, horizon_duration_s);
  std::vector<Control> seed(steps);
  State predicted = initial;
  Control previous = previous_applied_control;
  for (std::size_t index = 0U; index < steps; ++index) {
    const float elapsed_s = static_cast<float>(index) * dynamics.dt_s;
    const float remaining_s =
        std::max(maneuver_duration_s - elapsed_s, kStraightConnectorSettleTimeS);
    const float inverse_remaining_s = 1.0F / remaining_s;
    // Receding-horizon gains for the cubic boundary-value solution with zero
    // terminal velocity; past the maneuver they settle the rest at the
    // terminal point with a fixed time constant. This connector is valid
    // only on a straight route interval; curved intervals must follow their
    // geometry above.
    const float position_gain = 6.0F * inverse_remaining_s * inverse_remaining_s;
    const float velocity_gain = 4.0F * inverse_remaining_s;
    seed[index] = Control{
        .ax = position_gain * (terminal_route.x_m - predicted.x) -
              velocity_gain * predicted.vx + dynamics.linear_drag_1ps * predicted.vx,
        .ay = position_gain * (terminal_route.y_m - predicted.y) -
              velocity_gain * predicted.vy + dynamics.linear_drag_1ps * predicted.vy,
        .az = position_gain * (terminal_route.z_m - predicted.z) -
              velocity_gain * predicted.vz + dynamics.linear_drag_1ps * predicted.vz,
        .yaw_accel = -velocity_gain * predicted.yaw_rate,
    };
    limitControlSequence(std::span<Control>{&seed[index], 1U}, dynamics, previous,
                         dynamics.dt_s);
    previous = seed[index];
    predicted = integrateReference(predicted, seed[index], dynamics);
  }
  return seed;
}

[[nodiscard]] std::vector<State>
integrateControlSequence(const State& initial, const std::span<const Control> controls,
                         const DynamicsConfig& dynamics) {
  std::vector<State> states;
  states.reserve(controls.size() + 1U);
  states.push_back(initial);
  for (const Control& control : controls) {
    states.push_back(integrateReference(states.back(), control, dynamics));
  }
  return states;
}

[[nodiscard]] std::vector<Control>
attachTerminalRestTail(const State& initial, std::vector<Control>&& route_controls,
                       const DynamicsConfig& dynamics,
                       const Control previous_applied_control,
                       const StoppingCapability& stopping_capability) {
  if (route_controls.empty()) {
    return std::move(route_controls);
  }
  const std::vector<State> route_states =
      integrateControlSequence(initial, route_controls, dynamics);
  const std::size_t arrival_search_step_controls =
      finiteHorizonArrivalSearchStepControls(dynamics.dt_s);
  std::size_t preserved_prefix_control_count = route_controls.size();
  while (true) {
    std::optional<FiniteHorizon> finite = buildFiniteHorizon(
        route_states, route_controls, preserved_prefix_control_count, dynamics,
        previous_applied_control, makeFiniteHorizonConfig(stopping_capability));
    if (finite.has_value()) {
      return std::move(finite->controls);
    }
    if (preserved_prefix_control_count == 0U || arrival_search_step_controls == 0U) {
      return std::move(route_controls);
    }
    preserved_prefix_control_count =
        preserved_prefix_control_count > arrival_search_step_controls
            ? preserved_prefix_control_count - arrival_search_step_controls
            : 0U;
  }
}

} // namespace

std::vector<Control> buildGuideDirectedNominalSeed(
    const State& initial, const State& target,
    const std::span<const RouteSample3D> route, const float initial_route_station_m,
    const float reference_speed_mps, const DynamicsConfig& dynamics,
    const std::size_t steps, const Control previous_applied_control,
    const StoppingCapability& stopping_capability) {
  return buildGuideDirectedSeed(initial, target, route, initial_route_station_m,
                                reference_speed_mps, dynamics, steps,
                                previous_applied_control, stopping_capability);
}

std::vector<Control> buildFiniteRouteDirectedSeed(
    const State& initial, const State& target,
    const std::span<const RouteSample3D> route, const float initial_route_station_m,
    const float reference_speed_mps, const DynamicsConfig& dynamics,
    const std::size_t steps, const Control previous_applied_control,
    const StoppingCapability& stopping_capability) {
  std::vector<Control> route_controls = buildStraightRouteTerminalRestSeed(
      initial, target, route, initial_route_station_m, reference_speed_mps, dynamics,
      steps, previous_applied_control, stopping_capability);
  // The deterministic route candidate is itself a finite executable maneuver.
  // Publishing code may shorten it for newly observed occupied evidence, but it
  // must not have to discard the whole route-following prefix merely to obtain a
  // certified terminal rest state.
  return attachTerminalRestTail(initial, std::move(route_controls), dynamics,
                                previous_applied_control, stopping_capability);
}

std::vector<Control> buildCooperativeSeparationAcquisitionCandidates(
    const State& initial, const State& target,
    const std::span<const RouteSample3D> route, const float initial_route_station_m,
    const float reference_speed_mps,
    const CooperativeSeparationAcquisition& acquisition, const DynamicsConfig& dynamics,
    const CooperativeConfig& cooperative, const std::size_t steps,
    const Control previous_applied_control, const float first_control_interval_s,
    const StoppingCapability& stopping_capability) {
  if (steps == 0U || !(reference_speed_mps >= 0.0F)) {
    throw std::invalid_argument{"invalid cooperative acquisition input"};
  }
  constexpr std::array speed_scales{1.0F, 0.8F, 0.6F, 0.4F, 0.0F, -0.35F};
  constexpr std::array separation_scales{1.0F, 1.0F, 0.9F, 0.8F, 1.0F, 1.0F};
  const RouteSample current_route = sampleRoute(route, initial_route_station_m);
  const float target_distance = std::hypot(target.x - initial.x, target.y - initial.y);
  float forward_x = 1.0F;
  float forward_y = 0.0F;
  if (current_route.valid) {
    forward_x = current_route.tangent_x;
    forward_y = current_route.tangent_y;
  } else if (target_distance > 1.0e-3F) {
    forward_x = (target.x - initial.x) / target_distance;
    forward_y = (target.y - initial.y) / target_distance;
  }
  const float reverse_distance_m = std::max(10.0F, 2.0F * reference_speed_mps);
  const State reverse_target{.x = initial.x - reverse_distance_m * forward_x,
                             .y = initial.y - reverse_distance_m * forward_y,
                             .z = initial.z};
  const Control separation = resolveCooperativePreferredAcceleration(
      acquisition.preference, dynamics, cooperative);
  const std::size_t active_steps =
      std::clamp<std::size_t>(static_cast<std::size_t>(std::ceil(
                                  cooperative.candidate_duration_s / dynamics.dt_s)),
                              1U, steps);
  std::vector<Control> candidates(kCooperativeAcquisitionCandidateCount * steps);
  for (std::size_t candidate_index = 0U;
       candidate_index < kCooperativeAcquisitionCandidateCount; ++candidate_index) {
    const float speed_scale = speed_scales.at(candidate_index);
    std::vector<Control> candidate;
    if (speed_scale > 0.0F) {
      candidate = buildFiniteRouteDirectedSeed(
          initial, target, route, initial_route_station_m,
          reference_speed_mps * speed_scale, dynamics, steps, previous_applied_control,
          stopping_capability);
    } else if (speed_scale < 0.0F) {
      candidate = buildGuideDirectedNominalSeed(
          initial, reverse_target, {}, 0.0F, -reference_speed_mps * speed_scale,
          dynamics, steps, previous_applied_control, stopping_capability);
    } else {
      candidate = buildGuideDirectedNominalSeed(
          initial, initial, {}, 0.0F, 0.0F, dynamics, steps, previous_applied_control,
          stopping_capability);
    }
    for (std::size_t step = 0U; step < active_steps; ++step) {
      candidate[step].ax += separation_scales.at(candidate_index) * separation.ax;
      candidate[step].ay += separation_scales.at(candidate_index) * separation.ay;
      candidate[step].az += separation_scales.at(candidate_index) * separation.az;
    }
    limitControlSequence(candidate, dynamics, previous_applied_control,
                         first_control_interval_s);
    std::ranges::copy(candidate, candidates.begin() + static_cast<std::ptrdiff_t>(
                                                          candidate_index * steps));
  }
  return candidates;
}

std::vector<Control> buildCooperativeManeuverCandidates(
    const State& initial, const State& target, const std::span<const Control> nominal,
    const DynamicsConfig& dynamics, const CooperativeConfig& cooperative,
    const Control previous_applied_control, const float first_control_interval_s) {
  if (nominal.empty() || !(dynamics.dt_s > 0.0F) ||
      !(cooperative.candidate_acceleration_fraction > 0.0F) ||
      cooperative.candidate_acceleration_fraction > 1.0F ||
      !(cooperative.candidate_duration_s > 0.0F)) {
    throw std::invalid_argument{"invalid cooperative maneuver candidate input"};
  }
  std::vector<Control> candidates(kCooperativeManeuverCandidateCount * nominal.size());
  const float target_dx = target.x - initial.x;
  const float target_dy = target.y - initial.y;
  const float horizontal_speed = std::hypot(initial.vx, initial.vy);
  const float target_distance = std::hypot(target_dx, target_dy);
  float forward_x = 1.0F;
  float forward_y = 0.0F;
  if (horizontal_speed > 0.5F) {
    forward_x = initial.vx / horizontal_speed;
    forward_y = initial.vy / horizontal_speed;
  } else if (target_distance > 1.0e-3F) {
    forward_x = target_dx / target_distance;
    forward_y = target_dy / target_distance;
  }
  const float horizontal_bias = cooperative.candidate_acceleration_fraction *
                                dynamics.maximum_horizontal_acceleration_mps2;
  const float vertical_bias = cooperative.candidate_acceleration_fraction *
                              dynamics.maximum_vertical_acceleration_mps2;
  const std::size_t active_steps =
      std::clamp<std::size_t>(static_cast<std::size_t>(std::ceil(
                                  cooperative.candidate_duration_s / dynamics.dt_s)),
                              1U, nominal.size());
  const auto bias_for = [&](const CooperativeManeuver maneuver) {
    switch (maneuver) {
      case CooperativeManeuver::kKeep:
        return Control{};
      case CooperativeManeuver::kClimb:
        return Control{.az = vertical_bias};
      case CooperativeManeuver::kDescend:
        return Control{.az = -vertical_bias};
      case CooperativeManeuver::kLeft:
        return Control{.ax = -forward_y * horizontal_bias,
                       .ay = forward_x * horizontal_bias};
      case CooperativeManeuver::kRight:
        return Control{.ax = forward_y * horizontal_bias,
                       .ay = -forward_x * horizontal_bias};
      case CooperativeManeuver::kSlow:
        return Control{.ax = -forward_x * horizontal_bias,
                       .ay = -forward_y * horizontal_bias};
    }
    return Control{};
  };
  for (std::size_t candidate_index = 0U;
       candidate_index < kCooperativeManeuverCandidateCount; ++candidate_index) {
    const CooperativeManeuver maneuver =
        static_cast<CooperativeManeuver>(candidate_index);
    const Control bias = bias_for(maneuver);
    std::span<Control> candidate =
        std::span{candidates}.subspan(candidate_index * nominal.size(), nominal.size());
    for (std::size_t step = 0U; step < nominal.size(); ++step) {
      candidate[step] = nominal[step];
      if (step < active_steps) {
        candidate[step].ax += bias.ax;
        candidate[step].ay += bias.ay;
        candidate[step].az += bias.az;
      }
    }
    limitControlSequence(candidate, dynamics, previous_applied_control,
                         first_control_interval_s);
  }
  return candidates;
}

std::optional<float>
projectForwardRouteStation(const std::span<const RouteSample3D> route,
                           const State& state, const float minimum_station_m) noexcept {
  if (route.size() < 2U || !std::isfinite(minimum_station_m)) {
    return std::nullopt;
  }
  const MppiRouteProjection3D projection =
      projectOntoMppiRoute3D(state, route, minimum_station_m);
  return projection.valid
             ? std::optional<float>{std::max(projection.station_m, minimum_station_m)}
             : std::nullopt;
}

RiskTier maximumRequiredRiskTier(const std::span<const RouteSample3D> route,
                                 const float begin_station_m,
                                 const float end_station_m) noexcept {
  const float begin = std::min(begin_station_m, end_station_m);
  const float end = std::max(begin_station_m, end_station_m);
  RiskTier result = RiskTier::kPreferred;
  for (std::size_t index = 0U; index < route.size(); ++index) {
    const float previous_station =
        index == 0U ? route[index].station_m : route[index - 1U].station_m;
    const float next_station = index + 1U < route.size() ? route[index + 1U].station_m
                                                         : route[index].station_m;
    if (next_station < begin || previous_station > end) {
      continue;
    }
    result = static_cast<RiskTier>(
        std::max(static_cast<std::uint8_t>(result),
                 static_cast<std::uint8_t>(route[index].required_risk_tier)));
  }
  return result == RiskTier::kCollision ? RiskTier::kCritical : result;
}

// A quarter turn closes to within five degrees in two seconds; the
// autopilot's yaw response, a few tenths of a second, stays well inside that.
constexpr float kGazeRateGainPerSecond{1.5F};

GazeDecision applyGazeYawControls(
    const std::span<Control> controls, const std::span<State> horizon,
    const DynamicsConfig& dynamics, const float lookahead_s,
    const float minimum_displacement_m, const std::optional<float> rest_heading_rad,
    const float survey_yaw_rate_radps, const std::optional<GazeBodyLook>& body_look) {
  GazeDecision decision{};
  if (horizon.size() != controls.size() + 1U || !(dynamics.dt_s > 0.0F)) {
    return decision;
  }
  const float maximum_acceleration = dynamics.maximum_yaw_acceleration_radps2;
  const auto lookahead_steps = std::max<std::size_t>(
      1U, static_cast<std::size_t>(std::lround(lookahead_s / dynamics.dt_s)));
  // A survey keeps turning the way it already turns, so a climb that began
  // its sweep does not reverse it at every horizon.
  const float survey_direction = horizon.front().yaw_rate < 0.0F ? -1.0F : 1.0F;
  for (std::size_t index = 0U; index < controls.size(); ++index) {
    State& state = horizon[index];
    // Where the motion is headed over the lookahead, not where the velocity
    // points this instant: the velocity of a vehicle correcting its track at
    // 1 m/s swings through tens of degrees, and a gaze that followed it swung
    // with it (r488: the heading agreed with the turn it needed half the
    // time).
    const State& ahead = horizon[std::min(index + lookahead_steps, controls.size())];
    const float ahead_x = ahead.x - state.x;
    const float ahead_y = ahead.y - state.y;
    const bool moving = std::hypot(ahead_x, ahead_y) >= minimum_displacement_m;
    // The look at an unseen body's place (K87). At rest the heading turns to
    // the place. In motion it leaves the motion's heading by no more than
    // brings the place inside the frame of the sensor that reads bodies, and
    // only while that keeps the motion inside the forward sensor's field: a
    // place behind the motion is not looked at in flight (of 24 bodies taken
    // off unlooked while the vehicle moved, 10 stood more than 88 degrees off
    // its course, at 0.2 to 1.5 m/s: the meetings kept from 2a2541c7).
    std::optional<float> body_yaw;
    if (body_look.has_value()) {
      const float place_yaw =
          std::atan2(body_look->place.y - state.y, body_look->place.x - state.x);
      if (!moving) {
        body_yaw = place_yaw;
      } else {
        const float motion_yaw = std::atan2(ahead_y, ahead_x);
        const float aside =
            std::remainder(place_yaw - motion_yaw, 2.0F * std::numbers::pi_v<float>);
        const float turn = std::abs(aside) - body_look->frame_half_rad;
        if (turn > 0.0F && turn <= body_look->turn_rad) {
          body_yaw = motion_yaw + std::copysign(turn, aside);
        }
      }
    }
    // A climb or a descent with no heading to face, inside the cone of the
    // sensors that look up and down: the pair sees one wall of the shaft and
    // the planner keeps hoping for exits in the walls it has not seen (r607:
    // one or two of eight heading sectors faced per half metre of a 12 m
    // climb, then 20 s of probing exits at the top, 39 routes; r600 the
    // same). The survey turns the pair around the walls as they pass.
    const bool surveying = !moving && !rest_heading_rad.has_value() &&
                           !body_yaw.has_value() && survey_yaw_rate_radps > 0.0F &&
                           std::abs(ahead.z - state.z) >= minimum_displacement_m;
    if (index == 0U) {
      if (body_yaw.has_value()) {
        decision.rule = GazeRule::kBody;
        decision.target_yaw_rad = *body_yaw;
      } else if (moving) {
        decision.rule = GazeRule::kMotion;
        decision.target_yaw_rad = std::atan2(ahead_y, ahead_x);
      } else if (rest_heading_rad.has_value()) {
        decision.rule = GazeRule::kRest;
        decision.target_yaw_rad = *rest_heading_rad;
      } else if (surveying) {
        decision.rule = GazeRule::kSurvey;
        decision.target_yaw_rad = std::remainder(
            state.yaw + survey_direction * survey_yaw_rate_radps * lookahead_s,
            2.0F * std::numbers::pi_v<float>);
      } else {
        decision.rule = GazeRule::kNone;
        decision.target_yaw_rad = state.yaw;
      }
    }
    if (surveying) {
      controls[index].yaw_accel = std::clamp(
          (survey_direction * survey_yaw_rate_radps - state.yaw_rate) / dynamics.dt_s,
          -maximum_acceleration, maximum_acceleration);
      const State integrated = integrateReference(state, controls[index], dynamics);
      horizon[index + 1U].yaw = integrated.yaw;
      horizon[index + 1U].yaw_rate = integrated.yaw_rate;
      continue;
    }
    std::optional<float> target_yaw = body_yaw;
    if (!target_yaw.has_value() && moving) {
      target_yaw = std::atan2(ahead_y, ahead_x);
    } else if (!target_yaw.has_value()) {
      target_yaw = rest_heading_rad;
    }
    const float error_rad =
        target_yaw.has_value()
            ? std::remainder(*target_yaw - state.yaw, 2.0F * std::numbers::pi_v<float>)
            : 0.0F;
    // A turn rate proportional to the remaining angle, inside the yaw rate
    // limit. The rate that closes the angle at the full yaw deceleration is
    // the fastest plan, and it left no room for the autopilot's own yaw
    // response: flown on r488 to r490 the heading overshot and swung back
    // through 60 degrees and more, the turn it was making agreed with the turn
    // it needed half the time, and the vehicle spent 49 to 56 percent of its
    // ticks held to the unobserved speed for not facing its route.
    const float desired_rate_radps =
        std::clamp(kGazeRateGainPerSecond * error_rad, -dynamics.maximum_yaw_rate_radps,
                   dynamics.maximum_yaw_rate_radps);
    controls[index].yaw_accel =
        std::clamp((desired_rate_radps - state.yaw_rate) / dynamics.dt_s,
                   -maximum_acceleration, maximum_acceleration);
    const State integrated = integrateReference(state, controls[index], dynamics);
    horizon[index + 1U].yaw = integrated.yaw;
    horizon[index + 1U].yaw_rate = integrated.yaw_rate;
  }
  return decision;
}

std::optional<float> gazeRestHeading(const std::optional<RouteReference>& route,
                                     const float minimum_horizontal_share) {
  if (!route.has_value() || route->points == nullptr || route->points->empty()) {
    return std::nullopt;
  }
  // The sample the vehicle stands at: the first one not behind its station.
  const auto sample =
      std::ranges::find_if(*route->points, [&](const RouteSample3D& candidate) {
        return candidate.station_m >= route->initial_station_m;
      });
  const RouteSample3D& at =
      sample != route->points->end() ? *sample : route->points->back();
  const float horizontal = std::hypot(at.tangent_x, at.tangent_y);
  const float length = std::hypot(horizontal, at.tangent_z);
  if (!(length > 1.0e-6F) || horizontal / length <= minimum_horizontal_share) {
    return std::nullopt;
  }
  return std::atan2(at.tangent_y, at.tangent_x);
}

std::optional<float> gazeRestHeading(const MppiTickInput& input,
                                     const float minimum_horizontal_share) {
  if (input.gaze_place.has_value()) {
    return std::atan2(input.gaze_place->y - input.initial_state.y,
                      input.gaze_place->x - input.initial_state.x);
  }
  return gazeRestHeading(input.route.has_value() ? input.route : input.held_route,
                         minimum_horizontal_share);
}

GazeRule gazeRestRule(const MppiTickInput& input) noexcept {
  return !input.gaze_place.has_value() && !input.route.has_value() &&
                 input.held_route.has_value()
             ? GazeRule::kHeld
             : GazeRule::kRest;
}

} // namespace drone_city_nav::mppi

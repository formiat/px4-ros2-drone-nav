#pragma once

#include "drone_city_nav/executed_horizon_clearance_3d.hpp"
#include "drone_city_nav/moving_body_tracker_3d.hpp"
#include "drone_city_nav/mppi/mppi_types.hpp"
#include "drone_city_nav/route_3d.hpp"
#include "drone_city_nav/route_execution_contract_3d.hpp"
#include "drone_city_nav/sensor_braking_contract_3d.hpp"
#include "drone_city_nav/stopping_capability.hpp"
#include "drone_city_nav/types.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

namespace drone_city_nav {

enum class MppiSpeedLimiter : std::uint8_t {
  kCruise,
  kAbsolute,
  kCurvature,
  kSensorBraking,
  kGoal,
  kRouteEndpoint,
  kRouteConstraint,
  kBlockedRoute,
  kClearance,
  kRouteClearance,
  kUnobservedFrontier,
  kMovingBody,
};

struct MppiSpeedPolicyConfig {
  double cruise_speed_mps{5.0};
  double absolute_speed_limit_mps{10.0};
  double maximum_lateral_acceleration_mps2{4.0};
  StoppingCapability stopping_capability{};
  SensorBrakingContract3D sensor_braking_contract{};
  double goal_margin_m{2.0};
  double curvature_preview_distance_m{60.0};
  double curvature_measurement_window_m{5.0};
  double horizon_duration_s{6.0};
  double minimum_target_lookahead_m{30.0};
  double maximum_target_lookahead_m{100.0};
  // Tracking-error tube law applied to live evidence: the tracking error the
  // controller can accumulate within its response time must fit inside the
  // body clearance of the motion under execution. The floor keeps a tight
  // spot leavable; the body validation, not the speed policy, is the hard
  // authority there. Both mirror the route tube configuration.
  double clearance_response_time_s{0.15};
  double clearance_minimum_progress_speed_mps{1.0};
  // The reference speed may rise no faster than this. Every limiter can still
  // cut the reference immediately — a cap is always allowed to bite at once —
  // but a limit that lifts as the horizon shifts must not snap the reference
  // back up, because the controller answers each step with a fresh burst of
  // acceleration. The vehicle's own horizontal acceleration is the honest
  // rate: the reference climbs no faster than the airframe can follow it.
  double reference_speed_rise_mps2{4.0};
  // How late the vehicle follows a reference that falls: the distance laws
  // owe it as latency, so the reference handed to the controller is the limit
  // the vehicle meets once its response has taken effect.
  double reference_tracking_lag_s{0.0};
  // How many beams the forward sensor's frame holds when every one of them
  // observes: a stereo pair's frame carries only the rays of the pixels it
  // matched, so its whole is the pixel grid it samples; a lidar's frame
  // carries every beam, and zero leaves the frame's own count as the whole.
  std::size_t sensor_expected_beam_count{0U};
  // The smallest obstacle the profile promises to see at the guaranteed range
  // (specification K75): the scale the memory is read at for what was
  // observed beyond the distance field's window. Beams a degree apart leave
  // voxels of 0.25 m untouched past 14 m, and no obstacle of this size hides
  // among them while every block of it holds a voxel a beam went through.
  // Nought reads the memory voxel by voxel. The promise is the open sky's:
  // it stands on the ticks whose frame saw the sky open (K88), with the
  // range below; under a roof the voxel and the contract's own range stand.
  double guaranteed_obstacle_size_m{0.0};
  // How far the sensor promises to detect an obstacle of that size under a
  // sky its newest frame saw open; what is thinner is passed over there
  // (K76). Nought: no such promise, the contract's range on every tick.
  double open_sky_detection_range_m{0.0};
  // Roadmap item 21 (specification K66): what the vehicle keeps between its
  // centre and a moving body's envelope: what a vehicle that stands owes a
  // body walking at it by the encounters' measure, its own radius (0.35 m),
  // a reaction's walk and a stop's from 1.2 m/s (0.36 and 0.18 m). At 0.6 m,
  // the body's reach and the radius, the vehicle flew on over a head at the
  // planner's level: 0.81 m over one at 0.75 m/s, the margin -0.08 m (r4005).
  double moving_body_clearance_m{0.9};
};

// The share of its beams a frame observes (roadmap item 17 stage 0) that
// stands behind the contract's configured range, and the share at which the
// forward sensor is blind; the range falls linearly between.
inline constexpr double kSensorHealthyObservedFraction{0.3};
inline constexpr double kSensorBlindObservedFraction{0.02};
// The share of its configured range the forward sensor's frame alone grants
// (specification K9, K15): its observed fraction scaled between blind and
// healthy, or its light headroom where that is smaller (a frame whose light
// is running out observes as much as the light it has left, r800). The line
// of darkness (K14) and what the carried light is judged by (K12) read it.
[[nodiscard]] double sensorFrameShare(double observed_fraction,
                                      std::optional<double> light_headroom) noexcept;
// Under this share the braking contract reads the frame as blind: its range
// comes within a quarter metre of the 2 m margin and the vehicle rests.
inline constexpr double kSensorBlindFrameShare{0.35};

struct MppiSpeedPolicyInput {
  mppi::State state{};
  Point3 mission_goal{};
  std::span<const RouteSample3D> route;
  std::optional<double> route_endpoint_remaining_m;
  std::optional<double> route_constraint_speed_limit_mps;
  // Route distance to the first sample the raw world blocks, while the route
  // is still followed and a replacement is searched: the vehicle must be able
  // to stop before it.
  std::optional<double> blocked_route_remaining_m;
  // Where the motion the vehicle executes right now comes close to known
  // occupied evidence: how far along it each such point lies, and the body
  // clearance there. The tube law applies at each point, and the stopping law
  // decides what the vehicle may carry on the way to it. It also says how far
  // along that motion the evidence reaches: past the first unobserved sample
  // the sensor-braking contract's guaranteed range no longer applies, and the
  // same contract is read with the observed range instead.
  std::optional<ExecutedHorizonClearance3D> executed_horizon_clearance;
  // Route length from the vehicle's projection to the first route segment
  // whose body envelope reaches unobserved space, probed as far as the latest
  // scan is checked along the route. The executed horizon ends where the
  // vehicle can rest, so its own frontier is never beyond the stopping path;
  // the route says where the evidence ends ahead of that.
  std::optional<double> route_observed_range_m;
  // How far along mppiSpeedPolicyFacedDirection the memory has observed the
  // space the body would sweep. Read only under a forward sensor that does not
  // see all around, for a motion the vehicle does not face: what was seen
  // before is then the only witness, and an absent value is nothing seen.
  std::optional<double> unfaced_observed_range_m{};
  // Whether that motion heads back along the path the vehicle has flown: the
  // memory's range then answers for a frame too dim to see (specification
  // K15), because the way the vehicle came is never closed (I3).
  bool motion_along_flown_path{false};
  // The depth the forward sensor's silence ahead bounds a motion along the
  // heading by (roadmap item 18 stage 0b, specification F13): the rim of a
  // patch the pair matched nothing in, within its reach; absent where the
  // heading looks at no such patch.
  std::optional<double> sensor_silent_range_m{};
  // Roadmap item 31 (specification K46): the depth the pair's frame is empty
  // to under a sound light, a void frame; absent where the frame is not one.
  // The frame alone then stands behind that range: the void's safety is the
  // light and the braking contract, not the map.
  std::optional<double> sensor_void_range_m{};
  // Whether the carried light's driver reads it sound (roadmap item 29): a
  // frame blind under a sound light is the place's darkness, and the memory's
  // range, what the pair and the time-of-flight ring observed, answers for
  // every motion (specification K15, F18).
  bool light_reads_sound{false};
  // Where the route ahead comes close to known occupied evidence, in the same
  // form as the executed horizon. The horizon reaches only as far as the
  // vehicle can stop, so at low speed it cannot see the tight spot the route
  // enters next; the route's own clearance does not move with the speed, so
  // the same tube and stopping laws read off it bound the reference before the
  // vehicle accelerates into the constraint.
  std::optional<ExecutedHorizonClearance3D> route_clearance;
  // Where the column the vertical motion sweeps comes close to known occupied
  // evidence, in the same form: what a descent or a climb is heading into,
  // whatever the horizon and the route say of it. The same laws read off it
  // bound the vertical speed, and the reference by the motion's vertical
  // share.
  std::optional<ExecutedHorizonClearance3D> vertical_motion_clearance;
  // Age of the evidence the clearance samples were measured on: the time from
  // the observation the ESDF was built from to now. The horizon and the route
  // are read off that field, and the raw validators judge on the scan that
  // arrived since; whatever appeared in between is not in the samples. The
  // stopping law owes that interval as latency, on top of the reaction
  // latency, exactly as the sensor-braking contract owes its evidence age.
  double esdf_evidence_age_s{0.0};
  // The measured acceleration along the horizontal velocity. The stopping
  // laws charge the jerk ramp from it to the full deceleration.
  double forward_acceleration_mps2{0.0};
  // The measured acceleration along the vertical velocity, for the column's
  // laws.
  double vertical_forward_acceleration_mps2{0.0};
  // Reference speed the previous cycle published, and how long ago, for the
  // rise limit. Absent on the first cycle, which then starts unconstrained.
  std::optional<double> previous_reference_speed_mps;
  double elapsed_since_previous_reference_s{0.0};
  RouteEndpointSemantics3D route_endpoint_semantics{
      RouteEndpointSemantics3D::kContinuation};
  bool terminal_goal_limit_enabled{true};
  // The forward sensor's latest frame as a measurement (roadmap item 17
  // stage 0): the share of its beams that observed anything, and how old the
  // frame is. Absent, the configured contract stands.
  std::optional<double> sensor_observed_fraction{};
  std::optional<double> sensor_evidence_age_s{};
  // The frame, no older than the contract's evidence, saw nothing over the
  // vehicle within the sensor's range (K88).
  bool sky_open{false};
  // The promise the horizon planned on this tick will carry (K89): how long
  // the planner takes, by its own measured periods, to publish the next one.
  // What it takes over its floor is reaction latency to every law; past its
  // limit no speed is kept. Nought where no planner measures one.
  double renewal_promise_s{0.0};
  // The light the forward camera's latest frame has left, one while its gain
  // makes it up (roadmap item 17 stage 7); absent for a sensor that brings
  // its own.
  std::optional<double> sensor_light_headroom{};
  // The bodies the memory follows moving (K66), and how old that reading is.
  std::span<const MovingBody3D> followed_bodies{};
  double moving_body_age_s{0.0};
};

struct MppiSpeedPolicyResult {
  bool enabled{false};
  double reference_speed_mps{0.0};
  double cruise_limit_mps{0.0};
  double absolute_limit_mps{0.0};
  double curvature_limit_mps{std::numeric_limits<double>::infinity()};
  double sensor_braking_limit_mps{0.0};
  double goal_limit_mps{std::numeric_limits<double>::infinity()};
  double route_endpoint_limit_mps{std::numeric_limits<double>::infinity()};
  double route_constraint_limit_mps{std::numeric_limits<double>::infinity()};
  double blocked_route_limit_mps{std::numeric_limits<double>::infinity()};
  double clearance_limit_mps{std::numeric_limits<double>::infinity()};
  double route_clearance_limit_mps{std::numeric_limits<double>::infinity()};
  double unobserved_frontier_limit_mps{std::numeric_limits<double>::infinity()};
  // The moving bodies' law (K66) and the nearest body's gap it read.
  double moving_body_limit_mps{std::numeric_limits<double>::infinity()};
  double nearest_moving_body_m{std::numeric_limits<double>::infinity()};
  // The observed range the frontier limiter read the contract with.
  double unobserved_frontier_range_m{std::numeric_limits<double>::infinity()};
  // The range memory answered with for a motion the forward sensor did not
  // face; infinite where the rule did not apply.
  double unfaced_observed_range_m{std::numeric_limits<double>::infinity()};
  // The contract as this cycle measured it: the forward range the sensor's
  // frame stands behind and the evidence age charged.
  double sensor_measured_range_m{0.0};
  double sensor_evidence_age_s{0.0};
  // The renewal promise this cycle was planned under (K89).
  double renewal_promise_s{0.0};
  // The range the frame alone stands behind, before the memory answers back
  // along the flown path: what the carried light is judged by (K12).
  double sensor_frame_range_m{0.0};
  // The share of the configured range that frame grants (sensorFrameShare),
  // one where no frame was read: the range has a floor at the margin, this
  // has none, and it is what the evaluation shows as what the vehicle sees.
  double sensor_frame_share{1.0};
  // The reference before the rise limit, so diagnostics show when the limit is
  // what is holding the vehicle back.
  double unslewed_reference_speed_mps{0.0};
  bool reference_speed_rise_limited{false};
  // The column the vertical motion sweeps bounded the clearance's limit
  // under what the horizon alone gave (specification K69).
  bool vertical_column_limited{false};
  // The stopping laws were charged less deceleration than level flight has:
  // the motion is steep enough for the vertical axis to bound the stop
  // (specification K68).
  bool vertical_braking{false};
  // The contract took the open sky's promise in place of the voxel's range
  // (specification K75).
  bool open_sky_promise{false};
  double maximum_preview_curvature_1pm{0.0};
  double target_lookahead_m{0.0};
  // The forward sensor is blind along the motion and nothing is observed
  // along it: the vehicle holds where it stands.
  bool blind_along_motion{false};
  // The raw world stands on the route within the stop's margin: the route
  // leaves no free metre ahead, and the vehicle holds where it stands until
  // the route changes.
  bool route_remainder_spent{false};
  SensorBrakingAssessment3D sensor_braking_assessment{};
  MppiSpeedLimiter active_limiter{MppiSpeedLimiter::kGoal};
  RouteEndpointSemantics3D route_endpoint_semantics{
      RouteEndpointSemantics3D::kContinuation};
  bool route_endpoint_stop_required{false};
  bool terminal_goal_limit_enabled{true};
};

[[nodiscard]] double stoppingLimitedSpeed(double available_distance_m,
                                          double terminal_speed_mps,
                                          const StoppingCapability& capability,
                                          const SensorBrakingContract3D& contract,
                                          double forward_acceleration_mps2) noexcept;

// The direction a forward sensor has to face to see the motion the reference
// commands: the route's tangent where there is a route, the motion where
// there is none. Zero when neither names one.
[[nodiscard]] Vec3 mppiSpeedPolicyFacedDirection(const MppiSpeedPolicyInput& input);

// Roadmap item 21, specification K66: a body the memory follows moving owes
// the stopping law in every direction, unlike a wall beside the motion (which
// owes none: a wall does not step into the path). The speed the vehicle may
// carry toward a body is the one it can stop from before the body's envelope
// and the clearance, less what the body itself closes while the vehicle
// stops; the reference is bounded by that speed over the share of the
// commanded motion that closes on the body. A motion that does not close on
// the body owes it nothing, so the vehicle can always leave one that walks
// up to it; inside the envelope the body validation is the authority.
// `nearest_m` takes the least gap to a body's envelope where that is less.
//
// The reference this law lowers is followed, not commanded as a stop: under a
// falling reference the airframe slows 1.1 m/s^2 at the median (133 episodes
// of the reference 0.8 m/s or more under the speed for half a second, r3446,
// r3447, r3478 to r3480 and r3484: 0.64 at the lower quartile, 1.74 at the
// upper), not the 4 m/s^2 of a stop. Charged the stop's, the law let 2.2 to
// 2.4 m/s within 2.2 to 3.1 m of a body, and the vehicle came over it at
// 2.3 m/s with its reference at 0.3 (r3484); charged the median, a body that
// turned and walked at the vehicle was met while the vehicle lost 0.2 m/s in
// the first second of its reference's fall (r3534). The lower quartile is
// what the law may count on.
inline constexpr double kBodyLawDecelerationMps2{0.64};
[[nodiscard]] double movingBodyLimitedSpeed(const MppiSpeedPolicyInput& input,
                                            const MppiSpeedPolicyConfig& config,
                                            double& nearest_m) noexcept;

// The contract is read with the input's measured frame where it has one.
[[nodiscard]] MppiSpeedPolicyResult
evaluateMppiSpeedPolicy(const MppiSpeedPolicyConfig& configured,
                        const MppiSpeedPolicyInput& input);

[[nodiscard]] const char* mppiSpeedLimiterName(MppiSpeedLimiter limiter) noexcept;

} // namespace drone_city_nav

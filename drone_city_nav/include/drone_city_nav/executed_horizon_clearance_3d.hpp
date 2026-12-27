#pragma once

#include "drone_city_nav/control_contracts_3d.hpp"
#include "drone_city_nav/derived_clearance_3d.hpp"
#include "drone_city_nav/esdf_grid_3d.hpp"
#include "drone_city_nav/latest_sensor_clear_sight_3d.hpp"
#include "drone_city_nav/observed_occupancy_grid_3d.hpp"
#include "drone_city_nav/route_3d.hpp"
#include "drone_city_nav/sensor_braking_contract_3d.hpp"
#include "drone_city_nav/swept_footprint.hpp"

#include <cstddef>
#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace drone_city_nav {

// A sample of the motion under execution whose body clearance falls below the
// constraint threshold: how far along the remaining motion it lies, and the
// clearance there.
struct ConstrainedHorizonSample3D {
  double distance_m{0.0};
  double clearance_m{0.0};
  // The clearance the physical body itself keeps there, less the estimate's
  // vertical error (specification K27). The envelope's clearance is what the
  // tube law prices; where the envelope already stands in evidence, the
  // body's is the only margin left and bounds the reference by itself.
  // Infinite when it was not measured.
  double body_clearance_m{std::numeric_limits<double>::infinity()};
};

// Where the motion the vehicle is carrying out right now comes close to known
// occupied evidence.
//
// The speed policy needs this from the horizon under execution, not from the
// last controller candidate: a candidate that was never published moved
// nothing, and sizing the reference speed from its clearance makes the
// reference chase trajectories the vehicle never flew. It needs every
// constrained sample rather than the minimum over the whole horizon: a
// single grazing sample fifteen metres ahead is a reason to arrive there
// slowly, not a reason to crawl now, and reading it as an immediate cap makes
// the reference oscillate as the horizon shortens and lengthens around it.
// A mild constraint close by does not hide a tight one behind it either, so
// the samples are kept in path order for the policy to fold.
struct ExecutedHorizonClearance3D {
  bool available{false};
  // Every sample below the constraint threshold, nearest first.
  std::vector<ConstrainedHorizonSample3D> constrained_samples{};
  // Smallest body clearance anywhere on the remaining motion, for diagnostics.
  double minimum_clearance_m{std::numeric_limits<double>::infinity()};
  // Path length along the remaining motion to the first sample whose body
  // envelope reaches space the evidence has not observed. Unknown space is not
  // a clearance constraint — it stays traversable and carries no penalty — but
  // it is where the sensor's guarantee ends along this motion: nothing beyond
  // it has been seen, so the sensor-braking law reads this as the range the
  // evidence actually covers, in place of the range the sensor guarantees in
  // the open. Absent when the whole remaining motion runs through observed
  // space.
  std::optional<double> unobserved_distance_m{};
  // The sweeps whose clearance was read off the occupied voxels themselves
  // where the field's bound read a contact (specification K130).
  std::size_t voxel_readings{0U};
  // The constrained samples whose body's clearance was the least half a metre
  // lower or higher than the estimate puts the body, under what it reads
  // there (specification K27).
  std::size_t height_error_readings{0U};

  [[nodiscard]] bool constrained() const noexcept {
    return available && !constrained_samples.empty();
  }

  // Path length along the remaining motion to the first constrained sample.
  [[nodiscard]] double distanceToConstraintM() const noexcept {
    return constrained() ? constrained_samples.front().distance_m
                         : std::numeric_limits<double>::infinity();
  }

  // Body clearance at the first constrained sample.
  [[nodiscard]] double constrainedClearanceM() const noexcept {
    return constrained() ? constrained_samples.front().clearance_m
                         : std::numeric_limits<double>::infinity();
  }

  // The body's own clearance at the first constrained sample: what bounds the
  // reference where the envelope stands in evidence.
  [[nodiscard]] double constrainedBodyClearanceM() const noexcept {
    return constrained() ? constrained_samples.front().body_clearance_m
                         : std::numeric_limits<double>::infinity();
  }

  // The remaining motion enters space the evidence has not observed.
  [[nodiscard]] bool unobserved() const noexcept {
    return available && unobserved_distance_m.has_value();
  }

  // Path length along the remaining motion to the first unobserved sample.
  [[nodiscard]] double distanceToUnobservedM() const noexcept {
    return unobserved() ? *unobserved_distance_m
                        : std::numeric_limits<double>::infinity();
  }
};

// How far the clearance laws read the occupied voxels themselves in place of
// the distance field's bound (specification K130): the tube of the speed a
// contact is left at, 1 m/s at the 0.075 s response horizon (K18). The bound
// reads nought anywhere within a voxel of an occupied voxel; a body the voxels
// show clear by this much is read to keep it, which admits the speed the laws
// already call safe at a contact and no more.
inline constexpr double kOccupiedVoxelReadingM{0.075};

// Measures the remaining part of `horizon` from `first_remaining_state_index`
// against the current evidence. Samples whose clearance is unknown or off the
// grid are not constraints: unknown space stays traversable and carries no
// penalty, and the body validation remains the only hard authority. The first
// such sample is recorded as the end of the observed range along the motion.
// The field is a window round the vehicle: where it holds no answer, `memory`
// is asked whether the body's sweep was observed (specification K74), at the
// scale of `memory_obstacle_size_m`: a voxel no beam went through is observed
// when no obstacle of that size could hold it unseen.
// `occupied` is the memory's occupancy the field was built from. Where the field's
// bound reads a clearance under kOccupiedVoxelReadingM the occupied voxels'
// boxes are read themselves, up to that much, here and in the route's and the
// column's measures below (specification K130); without it the bound stands.
[[nodiscard]] ExecutedHorizonClearance3D measureExecutedHorizonClearance3D(
    const FiniteMotionHorizon3D& horizon, std::size_t first_remaining_state_index,
    const EsdfGrid3D& grid, std::span<const float> esdf_m,
    const SweptFootprintConfig& footprint, double constraint_clearance_m,
    const ObservedOccupancyGrid3D* memory = nullptr,
    double memory_obstacle_size_m = 0.0,
    const LatestSensorClearSight3D* sight = nullptr,
    const ObservedOccupancyGrid3D* occupied = nullptr);

// Route length from `from_station_m` to the start of the first route segment
// whose body envelope reaches space the evidence has not observed, probing no
// farther than `lookahead_m`. The executed horizon ends where the vehicle can
// come to rest, so the frontier it can find is never beyond the stopping path
// and it finds none while the vehicle can still stop before it; the route is
// where the vehicle goes next, and the evidence along it is probed as far as
// the latest scan is. Absent when the route stays observed through the
// lookahead, or ends inside it.
[[nodiscard]] std::optional<double>
measureRouteObservedRange3D(std::span<const RouteSample3D> route, double from_station_m,
                            double lookahead_m, const EsdfGrid3D& grid,
                            std::span<const float> esdf_m,
                            const SweptFootprintConfig& footprint,
                            const ObservedOccupancyGrid3D* memory = nullptr,
                            double memory_obstacle_size_m = 0.0,
                            const LatestSensorClearSight3D* sight = nullptr);

// How far from `origin` along `direction` the memory has observed every voxel
// the body sweeps, probing no farther than `maximum_range_m`. The distance
// field cannot say it: free and unknown are one input to it, and only the edge
// of its grid reads as unobserved (r500 read 20 m, the grid's edge, along a
// route that entered space no sensor had looked at 1 m ahead). A sensor set
// that does not look everywhere leaves memory the only witness of a motion it
// does not face. The body's own volume is not probed: the vehicle is there.
[[nodiscard]] double
measureObservedRangeAlong3D(const ObservedOccupancyGrid3D& occupancy,
                            const Point3& origin, const Vec3& direction,
                            double body_radius_m, double maximum_range_m);

// The first state of `horizon` that carries speed along a motion no sensor
// sees at that state's own planned heading, faster than memory admits along
// it; the horizon's size when there is none. States no faster than
// `rest_speed_mps` carry nothing, a state that is slowing down is the horizon
// doing what it should about a speed the vehicle already has, and the rule
// refuses only once the unseen motion has travelled `travel_allowance_m`, the
// clearance the validation envelope keeps beyond the body: a horizon's hover
// corrections drift at 0.27 to 0.33 m/s a few centimetres into space beside
// the body that nothing has looked at, and refused for them the vehicle stood
// with a reference of 2 m/s (r532: 78 standstills, 120 s of 461).
//
// A published horizon owns the vehicle for its whole lease, and the lease
// outlives the tick that published it: r518 lost the autopilot's position for
// 1.7 s to a timestamp reacquisition (the simulator had fallen behind the wall
// clock, as it does 10 to 15 times a camera flight), no horizon could be
// committed, and the resident one flew the vehicle through the route's turn,
// northward at 2 m/s while the pair still faced south-west, into a structure
// memory first held 0.67 s before the contact. The speed law bounds what the
// reference commands now; this bounds what a horizon may do after it.
[[nodiscard]] std::size_t firstUnseenMotionState3D(
    std::span<const MotionState3D> horizon, const ObservedOccupancyGrid3D& occupancy,
    const SensorBrakingContract3D& contract,
    const StoppingCapability& stopping_capability, double absolute_speed_limit_mps,
    double body_radius_m, double rest_speed_mps, double travel_allowance_m);

// Where the route ahead of `from_station_m` comes close to known occupied
// evidence, probing no farther than `lookahead_m`, in the same form the
// executed horizon reports.
//
// The executed horizon ends where the vehicle can come to rest, so how far it
// reaches is decided by the speed the reference already asked for: at rest it
// sees only the space beside the vehicle, admits cruise, and finds the tight
// spot ahead only once the vehicle is fast enough to reach into it. The route
// is the geometry the vehicle is committed to and its clearance profile does
// not move with the speed, so reading the same tube and stopping laws off it
// bounds the speed before the horizon grows into the constraint. Unobserved
// space is not reported here: it is a constraint on the sensor-braking range,
// which the route already answers for through measureRouteObservedRange3D.
[[nodiscard]] ExecutedHorizonClearance3D measureRouteClearance3D(
    std::span<const RouteSample3D> route, double from_station_m, double lookahead_m,
    const EsdfGrid3D& grid, std::span<const float> esdf_m,
    const SweptFootprintConfig& footprint, double constraint_clearance_m,
    const ObservedOccupancyGrid3D* occupied = nullptr);

// Where the vertical motion the vehicle carries right now comes close to known
// occupied evidence: the column the body sweeps under a descent, or over a
// climb, `reach_m` along it, in the form of the executed horizon. The horizon
// and the route are what the vehicle was asked to fly, and the vertical
// channel follows them loosely: a descent that ran steeper than its route
// passed the height it was to level at with a floor two metres under it,
// which the horizon met 1.9 m ahead at 2.6 m/s (r3177). The column says what
// the motion itself is heading into. Unavailable for a vehicle with no
// vertical motion; unobserved space is not reported.
[[nodiscard]] ExecutedHorizonClearance3D measureVerticalMotionClearance3D(
    const Point3& position, double vertical_velocity_mps, double reach_m,
    const EsdfGrid3D& grid, std::span<const float> esdf_m,
    const SweptFootprintConfig& footprint, double constraint_clearance_m,
    const ObservedOccupancyGrid3D* occupied = nullptr);

} // namespace drone_city_nav

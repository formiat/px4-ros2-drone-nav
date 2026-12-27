#include "drone_city_nav/executed_horizon_clearance_3d.hpp"

#include "drone_city_nav/raw_occupancy_clearance_3d.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

#include "swept_footprint_internal.hpp"

namespace drone_city_nav {
namespace {

[[nodiscard]] Point3 position(const MotionState3D& state) noexcept {
  return Point3{static_cast<double>(state.x), static_cast<double>(state.y),
                static_cast<double>(state.z)};
}

[[nodiscard]] double segmentLength(const Point3& first, const Point3& second) noexcept {
  return std::hypot(std::hypot(second.x - first.x, second.y - first.y),
                    second.z - first.z);
}

// The estimate's vertical error the body's clearance is measured with
// (specification K27): the camera estimator's height runs 0.3 to 0.6 m from
// the truth, 0.57 m by the end of an ordinary flight (r1183), 0.5 m after
// 2.8 s of dead reckoning (r1184), and a horizon that kept 0.3 m above a
// floor by the estimate put the feet on it (r1184).
constexpr double kEstimateVerticalErrorM{0.5};

// The largest uniform inflation of a footprint swept from `first` to `second`
// that clears the occupied voxels' boxes, no more than `cap_m`, over a cover
// of the sweep `step_m` a step: the footprint at each step's middle, grown by
// half the step.
[[nodiscard]] double sweptVoxelMarginM(const ObservedOccupancyGrid3D& occupied,
                                       const Point3& first, const Point3& second,
                                       SweptFootprintConfig footprint,
                                       const double step_m, const double cap_m) {
  footprint.sweep_step_m = step_m;
  const auto cover = swept_footprint_detail::makeConservativeSweepCover3D(
      first, FootprintBodyAxis{}, second, FootprintBodyAxis{}, footprint);
  if (!cover.valid()) {
    return 0.0;
  }
  const SweptFootprintConfig swept = swept_footprint_detail::inflatedSweepFootprint(
      footprint, cover, FootprintBodyAxis{});
  const RawClearanceBody3D body{.radius_m = swept.radius_m,
                                .lower_extent_m = swept.lower_extent_m,
                                .upper_extent_m = swept.upper_extent_m};
  double margin_m = cap_m;
  for (std::size_t interval = 0U; interval < cover.interval_count && margin_m > 0.0;
       ++interval) {
    const double ratio = (static_cast<double>(interval) + 0.5) /
                         static_cast<double>(cover.interval_count);
    margin_m = rawBodyInflationMargin3D(
        occupied, swept_footprint_detail::interpolateSweepPosition(cover, ratio), body,
        margin_m);
  }
  return margin_m;
}

// The clearance the laws read for a footprint swept from `first` to `second`,
// given the field's answer for it (specification K130). The field's query is
// a bound: from the centre of the voxel a sample of the footprint stands in
// to the centre of the nearest occupied voxel, less the sample's place in its
// own voxel, less a voxel's half diagonal. A sample in the layer of voxels
// beside an occupied one reads nought by it, so the footprint was held a whole
// voxel off every occupied voxel, whose own face stands up to a voxel before
// the surface it holds: in a shaft's throat the laws read a contact where the
// true body kept 0.45 m (r5453, r5181, r5525: the bound 0.22 m under the
// voxels at the mean, 0.39 at the most). Where the bound reads under the tube
// of the speed a contact is left at (kOccupiedVoxelReadingM) the occupied
// voxels are read themselves: the largest uniform inflation of the footprint
// that clears their boxes, no more than that tube. Both are lower bounds of
// the distance to the voxels and the larger stands, so a surface is never
// read farther than the face of the voxel that holds it, and the voxels'
// reading by itself admits no more than the speed the laws already call safe
// at a contact: a body the voxels show clear by that tube is not standing in
// them, and no more is said of it. Without the occupancy the bound stands.
[[nodiscard]] double sweptClearanceM(const EsdfGrid3D& grid,
                                     const ObservedOccupancyGrid3D* const occupied,
                                     const Point3& first, const Point3& second,
                                     const SweptFootprintConfig& footprint,
                                     const double bound_m) {
  const double voxel_m = static_cast<double>(grid.resolution_m);
  if (occupied == nullptr || grid.depth <= 1 || !(voxel_m > 0.0) ||
      !(bound_m < kOccupiedVoxelReadingM)) {
    return bound_m;
  }
  // The bound's own cover first, a voxel a step: a footprint grown by half
  // of that which the voxels still leave the tube is clear by it, and most
  // are. The rest are read an eighth of a voxel a step, so that the cover
  // costs the reading no more than a sixteenth.
  if (sweptVoxelMarginM(*occupied, first, second, footprint, footprint.sweep_step_m,
                        kOccupiedVoxelReadingM) >= kOccupiedVoxelReadingM) {
    return kOccupiedVoxelReadingM;
  }
  return std::max(bound_m,
                  sweptVoxelMarginM(*occupied, first, second, footprint,
                                    std::min(footprint.sweep_step_m, 0.125 * voxel_m),
                                    kOccupiedVoxelReadingM));
}

// The physical body alone, for the clearance a constrained sample's body keeps.
[[nodiscard]] SweptFootprintConfig
bodyFootprint(const SweptFootprintConfig& footprint) {
  SweptFootprintConfig body = footprint;
  body.radius_m = footprint.body_radius_m;
  body.lower_extent_m = footprint.body_lower_extent_m;
  body.upper_extent_m = footprint.body_upper_extent_m;
  return body;
}

// The body's clearance where the estimate puts it, and the error lower and
// higher: the least of the three. The query is conservative over the whole
// 3D offset of every sample, so a taller body would have lost the error
// sideways too; a shifted centre loses it only where the error lies. The
// shift is whole cells of the evidence grid (two of the 0.25 m grid), so
// the samples keep their place in the cells and the query answers as it
// does unshifted.
[[nodiscard]] double bodyClearanceM(const EsdfGrid3D& grid,
                                    const std::span<const float> esdf_m,
                                    const ObservedOccupancyGrid3D* const occupied,
                                    const Point3& first, const Point3& second,
                                    const SweptFootprintConfig& body,
                                    std::size_t& height_error_readings) {
  const double resolution_m = static_cast<double>(grid.resolution_m);
  const double error_m =
      resolution_m > 0.0
          ? std::ceil(kEstimateVerticalErrorM / resolution_m - 1.0e-9) * resolution_m
          : kEstimateVerticalErrorM;
  double clearance_m = std::numeric_limits<double>::infinity();
  // The clearance where the estimate puts the body: the first of the three.
  double unshifted_m = std::numeric_limits<double>::infinity();
  bool unshifted{true};
  for (const double shift_m : {0.0, -error_m, error_m}) {
    const Point3 shifted_first{first.x, first.y, first.z + shift_m};
    const Point3 shifted_second{second.x, second.y, second.z + shift_m};
    const DerivedFootprintClearance3D clearance = querySweptFootprintClearance3D(
        grid, esdf_m, shifted_first, shifted_second, body);
    if (clearance.evidence.known_clearance_observed) {
      clearance_m =
          std::min(clearance_m,
                   sweptClearanceM(grid, occupied, shifted_first, shifted_second, body,
                                   clearance.evidence.minimum_known_clearance_m));
    }
    if (unshifted) {
      unshifted_m = clearance_m;
      unshifted = false;
    }
  }
  height_error_readings += clearance_m < unshifted_m ? 1U : 0U;
  return clearance_m;
}

// Whether the memory has observed the body's sweep along a segment: its axis
// and the lines a body radius above, below and to either side, every half
// voxel. The distance field is a window round the vehicle (20 m, recentred
// before its edge), and outside it the field answers "unknown" for space the
// memory holds observed: a lidar that had seen 35 m of free air was flown as
// if the seen ended 12 to 20 m ahead (r3254: the frontier read at the window's
// edge). Where the field has no answer the memory is asked.
// Whether the memory has observed a voxel at the scale of an obstacle
// `block` voxels a side: the voxel itself, or, in every block of that side
// that holds it, some voxel a beam went through. An obstacle of that size
// that held the voxel would fill one of those blocks, and a block with an
// observed voxel in it is free there or shows its surface.
[[nodiscard]] bool observedAtScale(const ObservedOccupancyGrid3D& occupancy,
                                   const GridIndex3D cell, const int block) {
  if (occupancy.isKnown(cell)) {
    return true;
  }
  if (block <= 1) {
    return false;
  }
  for (int oz = 0; oz < block; ++oz) {
    for (int oy = 0; oy < block; ++oy) {
      for (int ox = 0; ox < block; ++ox) {
        bool observed{false};
        for (int z = 0; z < block && !observed; ++z) {
          for (int y = 0; y < block && !observed; ++y) {
            for (int x = 0; x < block && !observed; ++x) {
              observed = occupancy.isKnown(
                  GridIndex3D{cell.x - ox + x, cell.y - oy + y, cell.z - oz + z});
            }
          }
        }
        if (!observed) {
          return false;
        }
      }
    }
  }
  return true;
}

[[nodiscard]] bool memoryObservedSegment(const ObservedOccupancyGrid3D& occupancy,
                                         const Point3& first, const Point3& second,
                                         const double body_radius_m,
                                         const double obstacle_size_m) {
  const double step_m = 0.5 * occupancy.bounds().resolution_m;
  if (!(step_m > 0.0)) {
    return false;
  }
  const double length = segmentLength(first, second);
  const Vec3 along = length > 1.0e-9 ? Vec3{(second.x - first.x) / length,
                                            (second.y - first.y) / length,
                                            (second.z - first.z) / length}
                                     : Vec3{1.0, 0.0, 0.0};
  const Vec3 reference =
      std::abs(along.z) < 0.9 ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
  Vec3 across{along.y * reference.z - along.z * reference.y,
              along.z * reference.x - along.x * reference.z,
              along.x * reference.y - along.y * reference.x};
  const double across_length = std::hypot(std::hypot(across.x, across.y), across.z);
  across = Vec3{across.x / across_length, across.y / across_length,
                across.z / across_length};
  const Vec3 other{along.y * across.z - along.z * across.y,
                   along.z * across.x - along.x * across.z,
                   along.x * across.y - along.y * across.x};
  const std::array<Vec3, 5U> offsets{
      Vec3{},
      Vec3{across.x * body_radius_m, across.y * body_radius_m,
           across.z * body_radius_m},
      Vec3{-across.x * body_radius_m, -across.y * body_radius_m,
           -across.z * body_radius_m},
      Vec3{other.x * body_radius_m, other.y * body_radius_m, other.z * body_radius_m},
      Vec3{-other.x * body_radius_m, -other.y * body_radius_m,
           -other.z * body_radius_m},
  };
  const int block = std::max(
      1,
      static_cast<int>(std::lround(obstacle_size_m / occupancy.bounds().resolution_m)));
  const int steps = std::max(1, static_cast<int>(std::ceil(length / step_m)));
  for (int step = 0; step <= steps; ++step) {
    const double travelled_m =
        length * static_cast<double>(step) / static_cast<double>(steps);
    for (const Vec3& offset : offsets) {
      const std::optional<GridIndex3D> cell =
          occupancy.worldToCell(Point3{first.x + along.x * travelled_m + offset.x,
                                       first.y + along.y * travelled_m + offset.y,
                                       first.z + along.z * travelled_m + offset.z});
      if (!cell.has_value() || !observedAtScale(occupancy, *cell, block)) {
        return false;
      }
    }
  }
  return true;
}

} // namespace

ExecutedHorizonClearance3D measureExecutedHorizonClearance3D(
    const FiniteMotionHorizon3D& horizon, const std::size_t first_remaining_state_index,
    const EsdfGrid3D& grid, const std::span<const float> esdf_m,
    const SweptFootprintConfig& footprint, const double constraint_clearance_m,
    const ObservedOccupancyGrid3D* const memory, const double memory_obstacle_size_m,
    const LatestSensorClearSight3D* const sight,
    const ObservedOccupancyGrid3D* const occupied) {
  ExecutedHorizonClearance3D result;
  if (horizon.states.size() < 2U ||
      first_remaining_state_index + 1U >= horizon.states.size() || esdf_m.empty() ||
      !(constraint_clearance_m > 0.0)) {
    return result;
  }
  result.available = true;
  const SweptFootprintConfig body = bodyFootprint(footprint);
  double travelled_m{0.0};
  for (std::size_t index = first_remaining_state_index;
       index + 1U < horizon.states.size(); ++index) {
    const Point3 first = position(horizon.states[index]);
    const Point3 second = position(horizon.states[index + 1U]);
    const DerivedFootprintClearance3D clearance =
        querySweptFootprintClearance3D(grid, esdf_m, first, second, footprint);
    if (clearance.evidence.unknown_exposure && !result.unobserved_distance_m &&
        (memory == nullptr ||
         !memoryObservedSegment(*memory, first, second, footprint.body_radius_m,
                                memory_obstacle_size_m)) &&
        (sight == nullptr ||
         !clearSightCoversSegment(*sight, first, second,
                                  footprint.body_radius_m + memory_obstacle_size_m))) {
      result.unobserved_distance_m = travelled_m;
    }
    if (clearance.evidence.known_clearance_observed) {
      const double clearance_m =
          sweptClearanceM(grid, occupied, first, second, footprint,
                          clearance.evidence.minimum_known_clearance_m);
      result.voxel_readings +=
          clearance_m > clearance.evidence.minimum_known_clearance_m ? 1U : 0U;
      result.minimum_clearance_m = std::min(result.minimum_clearance_m, clearance_m);
      if (clearance_m < constraint_clearance_m) {
        result.constrained_samples.push_back(ConstrainedHorizonSample3D{
            .distance_m = travelled_m,
            .clearance_m = clearance_m,
            .body_clearance_m = bodyClearanceM(grid, esdf_m, occupied, first, second,
                                               body, result.height_error_readings)});
      }
    }
    travelled_m += segmentLength(first, second);
  }
  return result;
}

ExecutedHorizonClearance3D
measureRouteClearance3D(const std::span<const RouteSample3D> route,
                        const double from_station_m, const double lookahead_m,
                        const EsdfGrid3D& grid, const std::span<const float> esdf_m,
                        const SweptFootprintConfig& footprint,
                        const double constraint_clearance_m,
                        const ObservedOccupancyGrid3D* const occupied) {
  ExecutedHorizonClearance3D result;
  if (route.size() < 2U || !std::isfinite(from_station_m) ||
      !std::isfinite(lookahead_m) || !(lookahead_m > 0.0) || esdf_m.empty() ||
      !(constraint_clearance_m > 0.0)) {
    return result;
  }
  result.available = true;
  const SweptFootprintConfig body = bodyFootprint(footprint);
  const double end_station_m = from_station_m + lookahead_m;
  Point3 previous = sampleRoute3DAtStation(route, from_station_m).position;
  double previous_station_m = from_station_m;
  for (const RouteSample3D& sample : route) {
    if (sample.station_m <= from_station_m) {
      continue;
    }
    const DerivedFootprintClearance3D clearance = querySweptFootprintClearance3D(
        grid, esdf_m, previous, sample.position, footprint);
    if (clearance.evidence.known_clearance_observed) {
      const double clearance_m =
          sweptClearanceM(grid, occupied, previous, sample.position, footprint,
                          clearance.evidence.minimum_known_clearance_m);
      result.voxel_readings +=
          clearance_m > clearance.evidence.minimum_known_clearance_m ? 1U : 0U;
      result.minimum_clearance_m = std::min(result.minimum_clearance_m, clearance_m);
      if (clearance_m < constraint_clearance_m) {
        result.constrained_samples.push_back(ConstrainedHorizonSample3D{
            .distance_m = std::max(0.0, previous_station_m - from_station_m),
            .clearance_m = clearance_m,
            .body_clearance_m =
                bodyClearanceM(grid, esdf_m, occupied, previous, sample.position, body,
                               result.height_error_readings)});
      }
    }
    if (sample.station_m >= end_station_m) {
      break;
    }
    previous = sample.position;
    previous_station_m = sample.station_m;
  }
  return result;
}

ExecutedHorizonClearance3D measureVerticalMotionClearance3D(
    const Point3& position, const double vertical_velocity_mps, const double reach_m,
    const EsdfGrid3D& grid, const std::span<const float> esdf_m,
    const SweptFootprintConfig& footprint, const double constraint_clearance_m,
    const ObservedOccupancyGrid3D* const occupied) {
  ExecutedHorizonClearance3D result;
  const double step_m = static_cast<double>(grid.resolution_m);
  if (!std::isfinite(vertical_velocity_mps) || vertical_velocity_mps == 0.0 ||
      !std::isfinite(reach_m) || !(reach_m > 0.0) || !(step_m > 0.0) ||
      esdf_m.empty() || !(constraint_clearance_m > 0.0)) {
    return result;
  }
  result.available = true;
  const SweptFootprintConfig body = bodyFootprint(footprint);
  const double direction = vertical_velocity_mps < 0.0 ? -1.0 : 1.0;
  const int steps = static_cast<int>(std::ceil(reach_m / step_m));
  for (int step = 0; step < steps; ++step) {
    const double travelled_m = static_cast<double>(step) * step_m;
    const Point3 first{position.x, position.y, position.z + direction * travelled_m};
    const Point3 second{position.x, position.y, first.z + direction * step_m};
    const DerivedFootprintClearance3D clearance =
        querySweptFootprintClearance3D(grid, esdf_m, first, second, footprint);
    if (!clearance.evidence.known_clearance_observed) {
      continue;
    }
    const double clearance_m =
        sweptClearanceM(grid, occupied, first, second, footprint,
                        clearance.evidence.minimum_known_clearance_m);
    result.voxel_readings +=
        clearance_m > clearance.evidence.minimum_known_clearance_m ? 1U : 0U;
    result.minimum_clearance_m = std::min(result.minimum_clearance_m, clearance_m);
    if (clearance_m < constraint_clearance_m) {
      result.constrained_samples.push_back(ConstrainedHorizonSample3D{
          .distance_m = travelled_m,
          .clearance_m = clearance_m,
          .body_clearance_m = bodyClearanceM(grid, esdf_m, occupied, first, second,
                                             body, result.height_error_readings)});
    }
  }
  return result;
}

std::optional<double> measureRouteObservedRange3D(
    const std::span<const RouteSample3D> route, const double from_station_m,
    const double lookahead_m, const EsdfGrid3D& grid,
    const std::span<const float> esdf_m, const SweptFootprintConfig& footprint,
    const ObservedOccupancyGrid3D* const memory, const double memory_obstacle_size_m,
    const LatestSensorClearSight3D* const sight) {
  if (route.size() < 2U || !std::isfinite(from_station_m) ||
      !std::isfinite(lookahead_m) || !(lookahead_m > 0.0) || esdf_m.empty()) {
    return std::nullopt;
  }
  const double end_station_m = from_station_m + lookahead_m;
  Point3 previous = sampleRoute3DAtStation(route, from_station_m).position;
  double previous_station_m = from_station_m;
  for (const RouteSample3D& sample : route) {
    if (sample.station_m <= from_station_m) {
      continue;
    }
    const DerivedFootprintClearance3D clearance = querySweptFootprintClearance3D(
        grid, esdf_m, previous, sample.position, footprint);
    if (clearance.evidence.unknown_exposure &&
        (memory == nullptr ||
         !memoryObservedSegment(*memory, previous, sample.position,
                                footprint.body_radius_m, memory_obstacle_size_m)) &&
        // What the memory has not been handed yet the latest frame may have
        // looked through: its scans reach the memory 0.74 s old, and the seen
        // stood 22 to 27 m ahead of a lidar that sees 35 m (r3324, r3325).
        (sight == nullptr ||
         !clearSightCoversSegment(*sight, previous, sample.position,
                                  footprint.body_radius_m + memory_obstacle_size_m))) {
      return std::max(0.0, previous_station_m - from_station_m);
    }
    if (sample.station_m >= end_station_m) {
      break;
    }
    previous = sample.position;
    previous_station_m = sample.station_m;
  }
  return std::nullopt;
}

std::size_t firstUnseenMotionState3D(const std::span<const MotionState3D> horizon,
                                     const ObservedOccupancyGrid3D& occupancy,
                                     const SensorBrakingContract3D& contract,
                                     const StoppingCapability& stopping_capability,
                                     const double absolute_speed_limit_mps,
                                     const double body_radius_m,
                                     const double rest_speed_mps,
                                     const double travel_allowance_m) {
  double unseen_travel_m{0.0};
  double previous_speed_mps{std::numeric_limits<double>::infinity()};
  for (std::size_t index = 0U; index < horizon.size(); ++index) {
    const MotionState3D& state = horizon[index];
    const Vec3 velocity{static_cast<double>(state.vx), static_cast<double>(state.vy),
                        static_cast<double>(state.vz)};
    const double speed_mps = std::hypot(std::hypot(velocity.x, velocity.y), velocity.z);
    const bool slowing = speed_mps < previous_speed_mps;
    previous_speed_mps = speed_mps;
    if (index == 0U || slowing || speed_mps <= rest_speed_mps ||
        !sensorBrakingMotionUnfaced3D(contract, velocity,
                                      static_cast<double>(state.yaw))) {
      continue;
    }
    const double observed_range_m = measureObservedRangeAlong3D(
        occupancy,
        Point3{static_cast<double>(state.x), static_cast<double>(state.y),
               static_cast<double>(state.z)},
        velocity, body_radius_m, contract.guaranteed_detection_range_m);
    if (speed_mps <= sensorBrakingMemorySpeedMps(contract, stopping_capability,
                                                 absolute_speed_limit_mps, velocity,
                                                 observed_range_m)) {
      continue;
    }
    const MotionState3D& before = horizon[index - 1U];
    unseen_travel_m += std::hypot(std::hypot(static_cast<double>(state.x - before.x),
                                             static_cast<double>(state.y - before.y)),
                                  static_cast<double>(state.z - before.z));
    if (unseen_travel_m > travel_allowance_m) {
      return index;
    }
  }
  return horizon.size();
}

double measureObservedRangeAlong3D(const ObservedOccupancyGrid3D& occupancy,
                                   const Point3& origin, const Vec3& direction,
                                   const double body_radius_m,
                                   const double maximum_range_m) {
  const double length = std::hypot(std::hypot(direction.x, direction.y), direction.z);
  const double step_m = 0.5 * occupancy.bounds().resolution_m;
  if (!(length > 1.0e-9) || !(step_m > 0.0) || !(body_radius_m >= 0.0) ||
      !std::isfinite(maximum_range_m)) {
    return 0.0;
  }
  const Vec3 along{direction.x / length, direction.y / length, direction.z / length};
  // Two axes across the motion: the body's radius is probed on both.
  const Vec3 reference =
      std::abs(along.z) < 0.9 ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
  Vec3 across{along.y * reference.z - along.z * reference.y,
              along.z * reference.x - along.x * reference.z,
              along.x * reference.y - along.y * reference.x};
  const double across_length = std::hypot(std::hypot(across.x, across.y), across.z);
  across = Vec3{across.x / across_length, across.y / across_length,
                across.z / across_length};
  const Vec3 other{along.y * across.z - along.z * across.y,
                   along.z * across.x - along.x * across.z,
                   along.x * across.y - along.y * across.x};
  const std::array<Vec3, 5U> offsets{
      Vec3{},
      Vec3{across.x * body_radius_m, across.y * body_radius_m,
           across.z * body_radius_m},
      Vec3{-across.x * body_radius_m, -across.y * body_radius_m,
           -across.z * body_radius_m},
      Vec3{other.x * body_radius_m, other.y * body_radius_m, other.z * body_radius_m},
      Vec3{-other.x * body_radius_m, -other.y * body_radius_m,
           -other.z * body_radius_m},
  };
  // Each line across the body is followed until memory has not observed a
  // voxel, which ends what is observed along the motion, or until it meets a
  // voxel memory holds occupied, which closes that line: what lies behind a
  // known surface is unobserved and cannot be entered, and the clearance laws
  // own the surface. Read through it, a body's width beside a wall reached the
  // unobserved inside of the wall at once, and a vehicle in a corridor was
  // refused every motion it did not face.
  double observed_m = maximum_range_m;
  for (const Vec3& offset : offsets) {
    const int steps = static_cast<int>(
        std::floor((maximum_range_m - body_radius_m) / step_m + 1.0e-9));
    for (int step = 1; step <= steps; ++step) {
      const double range_m = body_radius_m + static_cast<double>(step) * step_m;
      const std::optional<GridIndex3D> cell =
          occupancy.worldToCell(Point3{origin.x + along.x * range_m + offset.x,
                                       origin.y + along.y * range_m + offset.y,
                                       origin.z + along.z * range_m + offset.z});
      if (!cell.has_value() || !occupancy.isKnown(*cell)) {
        observed_m = std::min(observed_m, range_m - step_m);
        break;
      }
      if (occupancy.isOccupied(*cell)) {
        break;
      }
    }
  }
  return std::max(observed_m, body_radius_m);
}

} // namespace drone_city_nav

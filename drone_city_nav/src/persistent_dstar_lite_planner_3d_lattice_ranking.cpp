#include "drone_city_nav/occupied_collision_oracle_3d.hpp"
#include "drone_city_nav/raw_occupancy_clearance_3d.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "persistent_dstar_lite_planner_3d_internal.hpp"

// Soft clearance ranking of the lattice: node clearances cached lazily against
// per-chunk change stamps, the ranking factor curves, and the chunk flags that
// let open air rank at unity without a query.

namespace drone_city_nav::detail {
namespace {

// Bounds the execution-time factor where the tube law admits almost nothing
// and no progress floor is configured: the ranking stays finite and an edge
// stays traversable however tight it is.
constexpr double kMinimumRankedTubeSpeedFraction{0.05};

} // namespace

double PlannerLattice3D::rankedEdgeCost(const PersistentPlannerNode3D first,
                                        const PersistentPlannerNode3D second) {
  const double raw_cost = rawEdgeCost(first, second);
  if (!std::isfinite(raw_cost) || config_->clearance_ranking_weight <= 0.0) {
    return raw_cost;
  }
  // Soft ranking only: a traversable edge stays traversable, it just costs
  // more the closer its endpoints run to confirmed occupied evidence. The raw
  // flight time is cached separately from the clearance, so an occupied
  // change inside the ranking reach re-derives only the cheap node clearance
  // and never the swept-footprint validation.
  // The ranking clearance is measured from the body surface, as the execution
  // risk model measures it, so a node centre one body radius from a wall
  // ranks as touching rather than as one metre clear.
  const double reach_m = config_->clearance_ranking_distance_m;
  if (!nearOccupied(pointFor(first), reach_m) &&
      !nearOccupied(pointFor(second), reach_m)) {
    return raw_cost;
  }
  const double clearance_m =
      std::max(0.0, std::min(nodeClearanceM(first), nodeClearanceM(second)) -
                        config_->physical_footprint.radius_m);
  return raw_cost * rankingFactorForBodyClearance(clearance_m);
}

double PlannerLattice3D::rankedEdgeCost(const PersistentPlannerNode3D first,
                                        const PersistentPlannerNode3D second,
                                        const double clearance_reach_m) {
  const double raw_cost = rawEdgeCost(first, second);
  if (!std::isfinite(raw_cost) || config_->clearance_ranking_weight <= 0.0 ||
      !(clearance_reach_m > 0.0)) {
    return raw_cost;
  }
  // The curve is scaled to the reach: an edge clear beyond it costs its raw
  // flight time, so the unranked heuristic stays tight in open space and the
  // search remains directed; only the band near occupied evidence is priced.
  if (!nearOccupied(pointFor(first), clearance_reach_m) &&
      !nearOccupied(pointFor(second), clearance_reach_m)) {
    return raw_cost;
  }
  const double clearance_m =
      std::max(0.0, std::min(nodeClearanceWithin(first, clearance_reach_m),
                             nodeClearanceWithin(second, clearance_reach_m)) -
                        config_->physical_footprint.radius_m);
  return raw_cost * rankingFactorForBodyClearance(clearance_m, clearance_reach_m);
}

double PlannerLattice3D::rankingFactorForBodyClearance(
    const double body_clearance_m) const noexcept {
  return rankingFactorForBodyClearance(body_clearance_m,
                                       config_->clearance_ranking_distance_m);
}

double PlannerLattice3D::rankingFactorForBodyClearance(
    const double body_clearance_m, const double distance_m) const noexcept {
  if (!(config_->clearance_ranking_weight > 0.0) || !(distance_m > 0.0) ||
      body_clearance_m >= distance_m) {
    return 1.0;
  }
  const double shortfall = 1.0 - body_clearance_m / distance_m;
  const double preference_factor =
      1.0 + config_->clearance_ranking_weight * shortfall * shortfall;
  // Execution spends on a tight metre the time the tube law leaves it: the
  // speed there is the clearance over the response time, no lower than the
  // progress floor, and the edge costs its flight time scaled by how far that
  // falls short of cruise. The floor keeps the factor finite at contact; a
  // route through it stays traversable, it only ranks as the slow crawl it is.
  const double cruise_mps = config_->time_model.maximum_horizontal_speed_mps;
  const double tube_speed_mps =
      std::max(kMinimumRankedTubeSpeedFraction * cruise_mps,
               trackingErrorTubeSpeedLimitMps(config_->tracking_error_tube,
                                              body_clearance_m, cruise_mps));
  const double execution_time_factor =
      tube_speed_mps > 0.0 ? cruise_mps / tube_speed_mps : 1.0;
  return preference_factor * execution_time_factor;
}

double PlannerLattice3D::pointClearanceM(const Point3& point) const {
  return deriveNodeClearance(point, config_->clearance_ranking_distance_m);
}

bool PlannerLattice3D::pointObserved(const Point3& point) const {
  if (!resident_collision_oracle_.has_value()) {
    return false;
  }
  const OccupiedCollisionWorld3D& world = resident_collision_oracle_->world();
  if (world.observed_occupancy == nullptr) {
    return true;
  }
  const ObservedOccupancyGrid3D& occupancy = *world.observed_occupancy;
  const auto known = [&occupancy](const Point3& probe) {
    const std::optional<GridIndex3D> cell = occupancy.worldToCell(probe);
    return cell.has_value() && occupancy.isKnown(*cell);
  };
  const double reach_m = std::max(0.0, config_->physical_footprint.radius_m);
  return known(point) && known(Point3{point.x + reach_m, point.y, point.z}) &&
         known(Point3{point.x - reach_m, point.y, point.z}) &&
         known(Point3{point.x, point.y + reach_m, point.z}) &&
         known(Point3{point.x, point.y - reach_m, point.z}) &&
         known(Point3{point.x, point.y, point.z + reach_m}) &&
         known(Point3{point.x, point.y, point.z - reach_m});
}

double PlannerLattice3D::rankedSegmentTimeS(const Point3& first, const Point3& second,
                                            const double clearance_reach_m) const {
  const double segment_s =
      minimumFlightTranslationTime3D(first, second, config_->time_model);
  if (!std::isfinite(segment_s) || config_->clearance_ranking_weight <= 0.0 ||
      !(clearance_reach_m > 0.0)) {
    return segment_s;
  }
  const double radius_m = config_->physical_footprint.radius_m;
  const double sample_step_m = std::max(0.5, 0.5 * config_->minimum_horizontal_step_m);
  const double length_m = distance3D(first, second);
  const auto samples = static_cast<std::size_t>(std::ceil(length_m / sample_step_m));
  double worst_factor = 1.0;
  for (std::size_t sample = 0U; sample <= samples; ++sample) {
    const double ratio =
        samples == 0U ? 0.0
                      : static_cast<double>(sample) / static_cast<double>(samples);
    const Point3 point{first.x + ratio * (second.x - first.x),
                       first.y + ratio * (second.y - first.y),
                       first.z + ratio * (second.z - first.z)};
    if (!nearOccupied(point, clearance_reach_m)) {
      continue;
    }
    const double body_clearance_m =
        std::max(0.0, deriveNodeClearance(point, clearance_reach_m) - radius_m);
    worst_factor =
        std::max(worst_factor,
                 rankingFactorForBodyClearance(body_clearance_m, clearance_reach_m));
  }
  return segment_s * worst_factor;
}

double PlannerLattice3D::rankedSegmentFactor(const Point3& first, const Point3& second,
                                             const SegmentRanking3D ranking) const {
  const double radius_m = config_->physical_footprint.radius_m;
  const double reach_m = config_->clearance_ranking_distance_m;
  const double sample_step_m = std::max(0.5, 0.5 * config_->minimum_horizontal_step_m);
  const double length_m = distance3D(first, second);
  const auto samples = static_cast<std::size_t>(std::ceil(length_m / sample_step_m));
  const auto factor_at = [&](const std::size_t sample) {
    const double ratio =
        samples == 0U ? 0.0
                      : static_cast<double>(sample) / static_cast<double>(samples);
    const Point3 point{first.x + ratio * (second.x - first.x),
                       first.y + ratio * (second.y - first.y),
                       first.z + ratio * (second.z - first.z)};
    // A sample with no occupied chunk within the ranking reach has the unit
    // factor: the chunk rings answer that without the raw search.
    if (!nearOccupied(point, reach_m)) {
      return 1.0;
    }
    return rankingFactorForBodyClearance(
        std::max(0.0, pointClearanceM(point) - radius_m));
  };
  if (ranking == SegmentRanking3D::kWorst) {
    double worst_factor = 1.0;
    for (std::size_t sample = 0U; sample <= samples; ++sample) {
      worst_factor = std::max(worst_factor, factor_at(sample));
    }
    return worst_factor;
  }
  if (samples == 0U) {
    return factor_at(0U);
  }
  // The mean along the segment, each sample weighing the length it stands
  // for: a segment costs what its metres cost, each at its own clearance, and
  // costs the same cut into pieces. Scaled whole by its worst sample, the
  // straight approach to a goal beside a wall ranked as a crawl from its first
  // metre, and a way round of many short segments, which carried that factor
  // on its last one alone, took its place (r5313, r5314: a quarter of the
  // inspection's legs of 2.5 m began on routes of 6 to 17 m).
  double sum = 0.5 * (factor_at(0U) + factor_at(samples));
  for (std::size_t sample = 1U; sample < samples; ++sample) {
    sum += factor_at(sample);
  }
  return sum / static_cast<double>(samples);
}

double PlannerLattice3D::rankedPathTimeS(const std::vector<Point3>& path,
                                         const FlightPathTimeProfile3D& profile,
                                         const SegmentRanking3D ranking) const {
  if (path.size() < 2U || !profile.valid ||
      profile.arrival_times_s.size() != path.size() ||
      profile.departure_times_s.size() != path.size()) {
    return 0.0;
  }
  double ranked_s = 0.0;
  for (std::size_t index = 0U; index + 1U < path.size(); ++index) {
    const double segment_s = std::max(0.0, profile.arrival_times_s[index + 1U] -
                                               profile.departure_times_s[index]);
    const double turn_s = std::max(0.0, profile.departure_times_s[index] -
                                            profile.arrival_times_s[index]);
    ranked_s += turn_s +
                segment_s * rankedSegmentFactor(path[index], path[index + 1U], ranking);
  }
  return ranked_s;
}

void PlannerLattice3D::resetNodeClearances() noexcept {
  node_clearance_cache_.clear();
  std::ranges::fill(chunk_change_epoch_, 0U);
  change_epoch_ = 0U;
  moved_clearances_.clear();
}

void PlannerLattice3D::noteChangedChunks(
    const std::unordered_set<OccupancyChunkIndex3D, OccupancyChunkIndex3DHash>&
        changed_chunks) {
  if (changed_chunks.empty()) {
    return;
  }
  // The placements answer the raw world, whatever the ranking's reach: left
  // behind the ranking's early return, a planner without clearance ranking
  // kept every node where the first world had placed it.
  forgetPlacementsNear(changed_chunks);
  if (clearanceRankingReachM() <= 0.0) {
    return;
  }
  ++change_epoch_;
  for (const OccupancyChunkIndex3D& chunk : changed_chunks) {
    const std::optional<std::size_t> slot = chunkSlot(chunk);
    if (!slot.has_value()) {
      continue;
    }
    chunk_change_epoch_[*slot] = change_epoch_;
    markNearOccupied(chunk);
  }
}

std::optional<std::size_t>
PlannerLattice3D::chunkSlot(const OccupancyChunkIndex3D& chunk) const noexcept {
  if (chunk.x < 0 || chunk.y < 0 || chunk.z < 0 || chunk.x >= chunk_columns_ ||
      chunk.y >= chunk_rows_ || chunk.z >= chunk_layers_) {
    return std::nullopt;
  }
  return (static_cast<std::size_t>(chunk.z) * static_cast<std::size_t>(chunk_rows_) +
          static_cast<std::size_t>(chunk.y)) *
             static_cast<std::size_t>(chunk_columns_) +
         static_cast<std::size_t>(chunk.x);
}

void PlannerLattice3D::markNearOccupied(const OccupancyChunkIndex3D& chunk) noexcept {
  const int radius = near_occupied_chunk_radius_;
  for (int z = chunk.z - radius; z <= chunk.z + radius; ++z) {
    for (int y = chunk.y - radius; y <= chunk.y + radius; ++y) {
      for (int x = chunk.x - radius; x <= chunk.x + radius; ++x) {
        const std::optional<std::size_t> slot =
            chunkSlot(OccupancyChunkIndex3D{x, y, z});
        if (!slot.has_value()) {
          continue;
        }
        // Ring one is the chunk itself and its neighbours; the recorded ring
        // is the nearest one that ever held occupied evidence.
        const int ring = 1 + std::max({std::abs(x - chunk.x), std::abs(y - chunk.y),
                                       std::abs(z - chunk.z)});
        std::uint8_t& recorded = chunk_occupied_ring_[*slot];
        if (recorded == 0U || ring < recorded) {
          recorded = static_cast<std::uint8_t>(ring);
        }
      }
    }
  }
}

bool PlannerLattice3D::nearOccupied(const Point3& point,
                                    const double reach_m) const noexcept {
  if (chunk_occupied_ring_.empty()) {
    return true;
  }
  constexpr int kChunkSize{OccupancyGrid3D::kChunkSize};
  const double chunk_span_m = kChunkSize * raw_bounds_.resolution_m;
  const OccupancyChunkIndex3D chunk{
      static_cast<int>(std::floor((point.x - raw_bounds_.origin_x) / chunk_span_m)),
      static_cast<int>(std::floor((point.y - raw_bounds_.origin_y) / chunk_span_m)),
      static_cast<int>(std::floor((point.z - raw_bounds_.origin_z) / chunk_span_m))};
  const std::optional<std::size_t> slot = chunkSlot(chunk);
  if (!slot.has_value()) {
    return true;
  }
  const std::uint8_t ring = chunk_occupied_ring_[*slot];
  if (ring == 0U) {
    return false;
  }
  // Evidence `ring` rings away lies at least (ring - 1) chunk spans away.
  const int rings_within_reach =
      1 + static_cast<int>(std::ceil(std::max(0.0, reach_m) / chunk_span_m));
  return ring <= rings_within_reach;
}

std::vector<PersistentPlannerNode3D> PlannerLattice3D::takeMovedClearances() {
  return std::exchange(moved_clearances_, {});
}

std::size_t PlannerLattice3D::clearancesRederived() const noexcept {
  return clearances_rederived_;
}

double PlannerLattice3D::clearanceDerivationMs() const noexcept {
  return std::chrono::duration<double, std::milli>(clearance_derivation_time_).count();
}

double PlannerLattice3D::rawSweepMs() const noexcept {
  return std::chrono::duration<double, std::milli>(raw_sweep_time_).count();
}

bool PlannerLattice3D::clearanceStale(const Point3& point, const double reach_m,
                                      const std::uint64_t change_epoch) const noexcept {
  if (change_epoch == change_epoch_ || chunk_change_epoch_.empty()) {
    return false;
  }
  constexpr int kChunkSize{OccupancyGrid3D::kChunkSize};
  const double chunk_span_m = kChunkSize * raw_bounds_.resolution_m;
  const auto chunk_of = [&](const double coordinate, const double origin) {
    return static_cast<int>(std::floor((coordinate - origin) / chunk_span_m));
  };
  const int minimum_x = std::max(0, chunk_of(point.x - reach_m, raw_bounds_.origin_x));
  const int maximum_x =
      std::min(chunk_columns_ - 1, chunk_of(point.x + reach_m, raw_bounds_.origin_x));
  const int minimum_y = std::max(0, chunk_of(point.y - reach_m, raw_bounds_.origin_y));
  const int maximum_y =
      std::min(chunk_rows_ - 1, chunk_of(point.y + reach_m, raw_bounds_.origin_y));
  const int minimum_z = std::max(0, chunk_of(point.z - reach_m, raw_bounds_.origin_z));
  const int maximum_z =
      std::min(chunk_layers_ - 1, chunk_of(point.z + reach_m, raw_bounds_.origin_z));
  const double reach_squared = reach_m * reach_m;
  for (int z = minimum_z; z <= maximum_z; ++z) {
    for (int y = minimum_y; y <= maximum_y; ++y) {
      const std::size_t row_offset =
          (static_cast<std::size_t>(z) * static_cast<std::size_t>(chunk_rows_) +
           static_cast<std::size_t>(y)) *
          static_cast<std::size_t>(chunk_columns_);
      for (int x = minimum_x; x <= maximum_x; ++x) {
        if (chunk_change_epoch_[row_offset + static_cast<std::size_t>(x)] <=
            change_epoch) {
          continue;
        }
        // The reach box over-approximates the reach sphere at the chunk
        // corners; a changed chunk whose box lies beyond the reach cannot
        // hold evidence within it.
        if (raw_occupancy_clearance_detail::chunkDistanceSquared3D(
                raw_bounds_, OccupancyChunkIndex3D{x, y, z}, point) <= reach_squared) {
          return true;
        }
      }
    }
  }
  return false;
}

std::optional<double>
PlannerLattice3D::cachedNodeClearance(const PersistentPlannerNode3D node,
                                      const double reach_m) {
  if (!node_clearance_cache_.contains(node)) {
    return std::nullopt;
  }
  return nodeClearanceWithin(node, reach_m);
}

double PlannerLattice3D::clearanceRankingReachM() const noexcept {
  return config_->clearance_ranking_weight > 0.0 ? config_->clearance_ranking_distance_m
                                                 : 0.0;
}

std::optional<double> PlannerLattice3D::fieldClearance(const Point3& point,
                                                       const double cap_m) const {
  using raw_occupancy_clearance_detail::intervalGap;
  if (clearance_field_ == nullptr || !clearance_field_->valid() ||
      cap_m > clearance_field_->maximumDistanceM()) {
    return std::nullopt;
  }
  const GridBounds3D& bounds = clearance_field_->bounds();
  const double resolution_m = bounds.resolution_m;
  const double half_m = 0.5 * resolution_m;
  // The field holds centre-to-centre distances. On each axis the two cell
  // centres bracketing the point are read; for the occupied cell nearest the
  // point, the bracketing centre on its side is nearer to it than the point
  // is to its box by at most the centre's shortfall from half a voxel, so
  // the minimum over the eight of (distance - shortfall) never exceeds the
  // true clearance, and equals it when every shortfall is zero.
  const auto lower_index = [&](const double coordinate, const double origin) {
    return static_cast<int>(std::floor((coordinate - origin) / resolution_m - 0.5));
  };
  const int lower_x = lower_index(point.x, bounds.origin_x);
  const int lower_y = lower_index(point.y, bounds.origin_y);
  const int lower_z = lower_index(point.z, bounds.origin_z);
  if (lower_x < 0 || lower_y < 0 || lower_z < 0 || lower_x + 1 >= bounds.width_cells ||
      lower_y + 1 >= bounds.height_cells || lower_z + 1 >= bounds.depth_cells) {
    return std::nullopt;
  }
  double clearance_m = cap_m;
  for (int dz = 0; dz <= 1; ++dz) {
    for (int dy = 0; dy <= 1; ++dy) {
      for (int dx = 0; dx <= 1; ++dx) {
        const GridIndex3D cell{lower_x + dx, lower_y + dy, lower_z + dz};
        const double centre_distance_m =
            std::min(static_cast<double>(clearance_field_->distanceAt(cell)),
                     clearance_field_->maximumDistanceM());
        const double shortfall_x = std::max(
            0.0, half_m - std::abs(point.x - (bounds.origin_x +
                                              (static_cast<double>(cell.x) + 0.5) *
                                                  resolution_m)));
        const double shortfall_y = std::max(
            0.0, half_m - std::abs(point.y - (bounds.origin_y +
                                              (static_cast<double>(cell.y) + 0.5) *
                                                  resolution_m)));
        const double shortfall_z = std::max(
            0.0, half_m - std::abs(point.z - (bounds.origin_z +
                                              (static_cast<double>(cell.z) + 0.5) *
                                                  resolution_m)));
        clearance_m = std::min(clearance_m, centre_distance_m -
                                                std::sqrt(shortfall_x * shortfall_x +
                                                          shortfall_y * shortfall_y +
                                                          shortfall_z * shortfall_z));
      }
    }
  }
  // The field leaves the launch-support contact cells out; the raw grid this
  // stands in for counts them.
  if (clearance_field_contact_ != nullptr) {
    for (const AxisAlignedBox3D& box : clearance_field_contact_->contact_cells) {
      const double dx = intervalGap(box.minimum.x, box.maximum.x, point.x);
      const double dy = intervalGap(box.minimum.y, box.maximum.y, point.y);
      const double dz = intervalGap(box.minimum.z, box.maximum.z, point.z);
      clearance_m = std::min(clearance_m, std::sqrt(dx * dx + dy * dy + dz * dz));
    }
  }
  return std::max(0.0, clearance_m);
}

double PlannerLattice3D::deriveNodeClearance(const Point3& point,
                                             const double cap_m) const {
  if (const std::optional<double> field_m = fieldClearance(point, cap_m)) {
    return *field_m;
  }
  double clearance_m = cap_m;
  if (resident_collision_oracle_.has_value()) {
    const OccupiedCollisionWorld3D& world = resident_collision_oracle_->world();
    if (world.observed_occupancy != nullptr) {
      clearance_m = std::min(
          clearance_m, rawEuclideanClearance3D(*world.observed_occupancy, point, cap_m,
                                               world.launch_support_contact));
    }
    if (world.static_occupancy != nullptr) {
      clearance_m = std::min(
          clearance_m, rawEuclideanClearance3D(*world.static_occupancy, point, cap_m,
                                               world.launch_support_contact));
    }
  }
  return clearance_m;
}

double PlannerLattice3D::nodeClearanceM(const PersistentPlannerNode3D node) {
  return nodeClearanceWithin(node, config_->clearance_ranking_distance_m);
}

double PlannerLattice3D::nodeClearanceWithin(const PersistentPlannerNode3D node,
                                             const double cap_m) {
  placeNode(node);
  const Point3 point = pointFor(node);
  const auto found = node_clearance_cache_.find(node);
  if (found != node_clearance_cache_.end()) {
    CachedNodeClearance& cached = found->second;
    // A value derived within a shorter reach that reached its cap says only
    // that nothing lies closer than that cap; a longer reach re-derives it.
    const bool reach_sufficient =
        cached.cap_m + 1.0e-9 >= cap_m || cached.clearance_m + 1.0e-9 < cached.cap_m;
    // Only a change closer than the cached clearance can move it: occupied
    // evidence added farther away cannot lower a minimum, and evidence removed
    // farther away was not the nearest. A clearance that reached its cap
    // knows nothing beyond the cap, so any change within it still counts.
    const double relevant_reach_m = cached.clearance_m + 1.0e-9 < cached.cap_m
                                        ? cached.clearance_m + 1.0e-6
                                        : cached.cap_m;
    if (reach_sufficient &&
        !clearanceStale(point, relevant_reach_m, cached.change_epoch)) {
      cached.change_epoch = change_epoch_;
      return std::min(cached.clearance_m, cap_m);
    }
    // Occupied evidence within reach changed since this clearance was
    // derived, or a longer reach is asked for: re-derive it, and hand the
    // node to the search when the move matters for its ranked labels.
    const double previous_m = cached.clearance_m;
    const double reach_m = std::max(cached.cap_m, cap_m);
    const auto derivation_started = std::chrono::steady_clock::now();
    cached.clearance_m = deriveNodeClearance(point, reach_m);
    clearance_derivation_time_ += std::chrono::steady_clock::now() - derivation_started;
    cached.cap_m = reach_m;
    cached.change_epoch = change_epoch_;
    ++clearances_rederived_;
    if (rankingRepairRequired(previous_m, cached.clearance_m)) {
      moved_clearances_.push_back(node);
    }
    return std::min(cached.clearance_m, cap_m);
  }
  const auto derivation_started = std::chrono::steady_clock::now();
  const double clearance_m = deriveNodeClearance(point, cap_m);
  clearance_derivation_time_ += std::chrono::steady_clock::now() - derivation_started;
  node_clearance_cache_.emplace(node,
                                CachedNodeClearance{.clearance_m = clearance_m,
                                                    .cap_m = cap_m,
                                                    .change_epoch = change_epoch_});
  return clearance_m;
}

bool PlannerLattice3D::rankingRepairRequired(
    const double previous_clearance_m,
    const double current_clearance_m) const noexcept {
  constexpr double kRankingRepairRelativeTolerance{0.05};
  const double radius_m = config_->physical_footprint.radius_m;
  const double previous_factor =
      rankingFactorForBodyClearance(std::max(0.0, previous_clearance_m - radius_m));
  const double current_factor =
      rankingFactorForBodyClearance(std::max(0.0, current_clearance_m - radius_m));
  return std::abs(current_factor - previous_factor) >
         kRankingRepairRelativeTolerance * std::max(previous_factor, current_factor);
}

} // namespace drone_city_nav::detail

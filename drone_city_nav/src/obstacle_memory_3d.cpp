#include "drone_city_nav/obstacle_memory_3d.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

namespace drone_city_nav {
namespace {

[[nodiscard]] bool finitePoint(const Point3& point) noexcept {
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

[[nodiscard]] double vectorNorm(const Vec3& vector) noexcept {
  return std::sqrt(vector.x * vector.x + vector.y * vector.y + vector.z * vector.z);
}

struct ClippedGridSegment3D {
  Point3 first{};
  Point3 second{};
};

[[nodiscard]] std::optional<ClippedGridSegment3D>
clipSegmentToGrid(const GridBounds3D& bounds, const Point3& first,
                  const Point3& second) noexcept {
  const Vec3 delta{second.x - first.x, second.y - first.y, second.z - first.z};
  double entry = 0.0;
  double exit = 1.0;
  const auto clip_axis = [&entry, &exit](const double origin, const double direction,
                                         const double minimum,
                                         const double maximum) noexcept {
    constexpr double kDirectionEpsilon{1.0e-12};
    if (std::abs(direction) <= kDirectionEpsilon) {
      return origin >= minimum && origin < maximum;
    }
    double near = (minimum - origin) / direction;
    double far = (maximum - origin) / direction;
    if (near > far) {
      std::swap(near, far);
    }
    entry = std::max(entry, near);
    exit = std::min(exit, far);
    return entry <= exit;
  };
  const double maximum_x = bounds.origin_x + bounds.resolution_m * bounds.width_cells;
  const double maximum_y = bounds.origin_y + bounds.resolution_m * bounds.height_cells;
  const double maximum_z = bounds.origin_z + bounds.resolution_m * bounds.depth_cells;
  if (!clip_axis(first.x, delta.x, bounds.origin_x, maximum_x) ||
      !clip_axis(first.y, delta.y, bounds.origin_y, maximum_y) ||
      !clip_axis(first.z, delta.z, bounds.origin_z, maximum_z)) {
    return std::nullopt;
  }

  const auto clamp_inside = [](const double value, const double minimum,
                               const double maximum) noexcept {
    return std::clamp(value, minimum, std::nextafter(maximum, minimum));
  };
  const auto point_at = [&first, &delta](const double ratio) noexcept {
    return Point3{first.x + ratio * delta.x, first.y + ratio * delta.y,
                  first.z + ratio * delta.z};
  };
  Point3 clipped_first = point_at(entry);
  Point3 clipped_second = point_at(exit);
  clipped_first.x = clamp_inside(clipped_first.x, bounds.origin_x, maximum_x);
  clipped_first.y = clamp_inside(clipped_first.y, bounds.origin_y, maximum_y);
  clipped_first.z = clamp_inside(clipped_first.z, bounds.origin_z, maximum_z);
  clipped_second.x = clamp_inside(clipped_second.x, bounds.origin_x, maximum_x);
  clipped_second.y = clamp_inside(clipped_second.y, bounds.origin_y, maximum_y);
  clipped_second.z = clamp_inside(clipped_second.z, bounds.origin_z, maximum_z);
  return ClippedGridSegment3D{.first = clipped_first, .second = clipped_second};
}

template<typename Visitor>
void visitIntersectedGridCells(const ObservedOccupancyGrid3D& grid, const Point3& first,
                               const Point3& second, Visitor visitor) {
  const std::optional<ClippedGridSegment3D> clipped =
      clipSegmentToGrid(grid.bounds(), first, second);
  if (!clipped.has_value()) {
    return;
  }
  const std::optional<GridIndex3D> first_cell = grid.worldToCell(clipped->first);
  const std::optional<GridIndex3D> last_cell = grid.worldToCell(clipped->second);
  if (!first_cell.has_value() || !last_cell.has_value()) {
    return;
  }

  GridIndex3D current = *first_cell;
  visitor(current);
  if (current == *last_cell) {
    return;
  }

  const GridBounds3D& bounds = grid.bounds();
  const Vec3 delta{clipped->second.x - clipped->first.x,
                   clipped->second.y - clipped->first.y,
                   clipped->second.z - clipped->first.z};
  const auto step_for = [](const double value) noexcept {
    if (value > 0.0) {
      return 1;
    }
    if (value < 0.0) {
      return -1;
    }
    return 0;
  };
  const int step_x = step_for(delta.x);
  const int step_y = step_for(delta.y);
  const int step_z = step_for(delta.z);
  const double infinity = std::numeric_limits<double>::infinity();
  const auto parameter_delta = [resolution = bounds.resolution_m,
                                infinity](const double value) noexcept {
    return value == 0.0 ? infinity : resolution / std::abs(value);
  };
  const auto next_boundary_parameter = [resolution = bounds.resolution_m, infinity](
                                           const double coordinate, const double origin,
                                           const int cell, const int step,
                                           const double direction) noexcept {
    if (step == 0) {
      return infinity;
    }
    const double boundary =
        origin + static_cast<double>(cell + (step > 0 ? 1 : 0)) * resolution;
    return std::max(0.0, (boundary - coordinate) / direction);
  };
  double next_x = next_boundary_parameter(clipped->first.x, bounds.origin_x, current.x,
                                          step_x, delta.x);
  double next_y = next_boundary_parameter(clipped->first.y, bounds.origin_y, current.y,
                                          step_y, delta.y);
  double next_z = next_boundary_parameter(clipped->first.z, bounds.origin_z, current.z,
                                          step_z, delta.z);
  const double delta_x = parameter_delta(delta.x);
  const double delta_y = parameter_delta(delta.y);
  const double delta_z = parameter_delta(delta.z);
  const std::size_t maximum_cells = static_cast<std::size_t>(bounds.width_cells) +
                                    static_cast<std::size_t>(bounds.height_cells) +
                                    static_cast<std::size_t>(bounds.depth_cells) + 3U;
  constexpr double kTieTolerance{1.0e-12};
  for (std::size_t visited = 1U; visited < maximum_cells && current != *last_cell;
       ++visited) {
    const double next = std::min({next_x, next_y, next_z});
    if (!std::isfinite(next)) {
      return;
    }
    if (next_x <= next + kTieTolerance) {
      current.x += step_x;
      next_x += delta_x;
    }
    if (next_y <= next + kTieTolerance) {
      current.y += step_y;
      next_y += delta_y;
    }
    if (next_z <= next + kTieTolerance) {
      current.z += step_z;
      next_z += delta_z;
    }
    if (!grid.contains(current)) {
      return;
    }
    visitor(current);
  }
}

[[nodiscard]] bool validVolume(const DynamicAgentLidarVolume& volume) noexcept {
  return finitePoint(volume.position) && std::isfinite(volume.radius_m) &&
         volume.radius_m > 0.0 && std::isfinite(volume.lower_extent_m) &&
         volume.lower_extent_m >= 0.0 && std::isfinite(volume.upper_extent_m) &&
         volume.upper_extent_m >= 0.0;
}

[[nodiscard]] bool
cellIntersectsVolume(const GridBounds3D& bounds, const GridIndex3D cell,
                     const DynamicAgentLidarVolume& volume) noexcept {
  const Point3 cell_minimum{
      bounds.origin_x + static_cast<double>(cell.x) * bounds.resolution_m,
      bounds.origin_y + static_cast<double>(cell.y) * bounds.resolution_m,
      bounds.origin_z + static_cast<double>(cell.z) * bounds.resolution_m,
  };
  const Point3 cell_maximum{cell_minimum.x + bounds.resolution_m,
                            cell_minimum.y + bounds.resolution_m,
                            cell_minimum.z + bounds.resolution_m};
  const double volume_minimum_z = volume.position.z - volume.lower_extent_m;
  const double volume_maximum_z = volume.position.z + volume.upper_extent_m;
  if (cell_maximum.z < volume_minimum_z || cell_minimum.z > volume_maximum_z) {
    return false;
  }
  const double delta_x = std::max(
      {cell_minimum.x - volume.position.x, 0.0, volume.position.x - cell_maximum.x});
  const double delta_y = std::max(
      {cell_minimum.y - volume.position.y, 0.0, volume.position.y - cell_maximum.y});
  return delta_x * delta_x + delta_y * delta_y <= volume.radius_m * volume.radius_m;
}

[[nodiscard]] bool validConfig(const ObstacleMemory3DConfig& config) noexcept {
  return std::isfinite(config.maximum_range_m) && config.maximum_range_m > 0.0 &&
         std::isfinite(config.minimum_range_m) && config.minimum_range_m >= 0.0 &&
         config.minimum_range_m < config.maximum_range_m && config.scan_stride > 0 &&
         config.integration_threads > 0 && config.hit_weight > 0 &&
         config.miss_weight > 0 && config.minimum_score <= config.free_score &&
         config.free_score < 0 && config.occupied_score > 0 &&
         config.occupied_score <= config.maximum_score &&
         config.free_score < config.occupied_score &&
         std::isfinite(config.nominal_evidence_interval_s) &&
         config.nominal_evidence_interval_s > 0.0 &&
         std::isfinite(config.maximum_evidence_interval_s) &&
         config.maximum_evidence_interval_s >= config.nominal_evidence_interval_s;
}

} // namespace

ObstacleMemory3D::ObstacleMemory3D(const GridBounds3D& bounds,
                                   ObstacleMemory3DConfig config)
    : config_{config},
      grid_{bounds},
      tracker_{MovingBodyTrackerConfig3D{.match_m = config.moving_match_m,
                                         .least_voxels = config.moving_least_voxels}} {
  if (!validConfig(config_)) {
    throw std::invalid_argument{"invalid ObstacleMemory3D config"};
  }
}

ObstacleMemory3DStats ObstacleMemory3D::integrateScan(const LidarScan3DView& scan) {
  ObstacleMemory3DStats stats{.source_beams = scan.beams.size()};
  if (!finitePoint(scan.origin_map)) {
    stats.invalid_beams = scan.beams.size();
    return stats;
  }
  static_cast<void>(evidenceIntervalSeconds(scan, stats));
  if (stats.stale_acquisition) {
    return stats;
  }
  liftSweep();
  const std::size_t stride = static_cast<std::size_t>(config_.scan_stride);
  const double maximum_range_m =
      scan.maximum_range_m > 0.0
          ? std::min(scan.maximum_range_m, config_.maximum_range_m)
          : config_.maximum_range_m;
  const auto trace_beams = [&](const std::size_t first, const std::size_t last,
                               ScanEvidence& evidence, ObstacleMemory3DStats& share) {
    for (std::size_t index = first; index < last; index += stride) {
      const LidarBeam3D& beam = scan.beams[index];
      const double direction_norm = vectorNorm(beam.direction_map);
      if (!beam.valid || !std::isfinite(beam.range_m) ||
          beam.range_m < config_.minimum_range_m || !(direction_norm > 1.0e-9) ||
          !std::isfinite(direction_norm)) {
        ++share.invalid_beams;
        continue;
      }
      ++share.processed_beams;
      share.hit_beams += beam.hit ? 1U : 0U;
      share.miss_beams += beam.hit ? 0U : 1U;
      share.surface_beams += beam.surface_only ? 1U : 0U;
      integrateRay(scan.origin_map, beam, maximum_range_m, evidence, share);
    }
  };
  const auto since_ms = [](const std::chrono::steady_clock::time_point started) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                     started)
        .count();
  };
  const auto trace_started = std::chrono::steady_clock::now();
  ScanEvidence scan_evidence;
  // The threads are for the rays traced to the sensor's whole range (K75). A
  // scan that names a range of its own was taken under a roof (K88): its rays
  // are short, and it is traced on one thread, as before the threads were the
  // configuration's (four of them under a roof cost the stack 0.7 of a core
  // at p95, r4143 and r4147 against r4116 and r4117).
  const std::size_t threads =
      scan.maximum_range_m > 0.0
          ? 1U
          : static_cast<std::size_t>(config_.integration_threads);
  const std::size_t traced = (scan.beams.size() + stride - 1U) / stride;
  if (threads <= 1U || traced < 2U * threads) {
    trace_beams(0U, scan.beams.size(), scan_evidence, stats);
  } else {
    // Contiguous shares of the traced beams, each starting on the stride.
    const std::size_t share_beams = ((traced + threads - 1U) / threads) * stride;
    const auto share_end = [&](const std::size_t share) {
      return std::min(scan.beams.size(), (share + 1U) * share_beams);
    };
    std::vector<ScanEvidence> evidence(threads - 1U);
    std::vector<ObstacleMemory3DStats> shares(threads - 1U);
    {
      std::vector<std::jthread> workers;
      workers.reserve(threads - 1U);
      for (std::size_t share = 1U; share < threads; ++share) {
        workers.emplace_back([&, share] {
          trace_beams(std::min(scan.beams.size(), share * share_beams),
                      share_end(share), evidence.at(share - 1U), shares.at(share - 1U));
        });
      }
      trace_beams(0U, share_end(0U), scan_evidence, stats);
    }
    for (std::size_t share = 0U; share + 1U < threads; ++share) {
      for (const auto& [chunk_index, chunk] : evidence.at(share)) {
        ScanEvidenceChunk& joined = scan_evidence[chunk_index];
        for (std::size_t word = 0U; word < OccupancyGrid3D::kWordsPerChunk; ++word) {
          joined.observed.at(word) |= chunk.observed.at(word);
          joined.occupied.at(word) |= chunk.occupied.at(word);
          joined.measured.at(word) |= chunk.measured.at(word);
          joined.moving.at(word) |= chunk.moving.at(word);
          joined.warm.at(word) |= chunk.warm.at(word);
        }
      }
      const ObstacleMemory3DStats& traced_share = shares.at(share);
      stats.invalid_beams += traced_share.invalid_beams;
      stats.processed_beams += traced_share.processed_beams;
      stats.hit_beams += traced_share.hit_beams;
      stats.miss_beams += traced_share.miss_beams;
      stats.surface_beams += traced_share.surface_beams;
      stats.outside_endpoints += traced_share.outside_endpoints;
      stats.grazed_surface_voxels += traced_share.grazed_surface_voxels;
      stats.rays_ended_at_surface += traced_share.rays_ended_at_surface;
    }
  }
  if (decay_epoch_ns_ <= 0 && scan.acquisition_stamp_ns > 0) {
    decay_epoch_ns_ = scan.acquisition_stamp_ns;
  }
  const std::int64_t now_ms =
      scan.acquisition_stamp_ns > 0 && decay_epoch_ns_ > 0
          ? (scan.acquisition_stamp_ns - decay_epoch_ns_) / 1'000'000
          : 0;
  stats.trace_ms = since_ms(trace_started);
  const auto apply_started = std::chrono::steady_clock::now();
  for (const auto& [chunk_index, chunk_evidence] : scan_evidence) {
    applyChunkEvidence(chunk_index, chunk_evidence, now_ms, stats);
  }
  stats.apply_ms = since_ms(apply_started);
  const auto layers_started = std::chrono::steady_clock::now();
  if (config_.decay_seconds_per_confirmation > 0.0 && scan.acquisition_stamp_ns > 0) {
    decayUnconfirmed(now_ms, stats);
  }
  if (config_.moving_life_s > 0.0) {
    settleMoving(now_ms, stats);
    followMoving(scan_evidence, scan, now_ms, stats);
  }
  stats.layers_ms = since_ms(layers_started);
  // Every integrated scan is a revision, whether or not a voxel changed state:
  // the revision is published with the scan's stamp, and the consumer holds a
  // revision to one stamp and one content. A lidar's scan always moves some
  // voxel; the stereo pair of a hovering vehicle looks at the same wall and
  // moves none, the same revision went out under the next scan's stamp, and
  // the planner refused it as an identity conflict and then the snapshots
  // after it (1 to 16 times a camera flight, never on the lidar; r530 waited
  // 31 s for a world it would accept, r529 the same).
  ++revision_;
  return stats;
}

double ObstacleMemory3D::evidenceIntervalSeconds(const LidarScan3DView& scan,
                                                 ObstacleMemory3DStats& stats) {
  if (scan.acquisition_stamp_ns <= 0) {
    stats.evidence_interval_s = config_.nominal_evidence_interval_s;
    return stats.evidence_interval_s;
  }
  if (last_evidence_stamp_ns_ > 0 &&
      scan.acquisition_stamp_ns <= last_evidence_stamp_ns_) {
    stats.stale_acquisition = true;
    return 0.0;
  }
  const double interval_s =
      last_evidence_stamp_ns_ <= 0
          ? config_.nominal_evidence_interval_s
          : 1.0e-9 * static_cast<double>(scan.acquisition_stamp_ns -
                                         last_evidence_stamp_ns_);
  last_evidence_stamp_ns_ = scan.acquisition_stamp_ns;
  stats.evidence_interval_s = std::min(interval_s, config_.maximum_evidence_interval_s);
  return stats.evidence_interval_s;
}

GridIndex3D ObstacleMemory3D::cellFromChunkBit(const OccupancyChunkIndex3D chunk,
                                               const std::size_t bit_index) noexcept {
  constexpr std::size_t kChunkSize =
      static_cast<std::size_t>(OccupancyGrid3D::kChunkSize);
  const std::size_t local_z = bit_index / (kChunkSize * kChunkSize);
  const std::size_t local_y = (bit_index / kChunkSize) % kChunkSize;
  const std::size_t local_x = bit_index % kChunkSize;
  return GridIndex3D{
      .x = chunk.x * OccupancyGrid3D::kChunkSize + static_cast<int>(local_x),
      .y = chunk.y * OccupancyGrid3D::kChunkSize + static_cast<int>(local_y),
      .z = chunk.z * OccupancyGrid3D::kChunkSize + static_cast<int>(local_z),
  };
}

void ObstacleMemory3D::recordScanEvidence(const GridIndex3D index, const bool occupied,
                                          const bool measured,
                                          ScanEvidence& scan_evidence,
                                          ScanEvidenceCursor& cursor, const bool moving,
                                          const bool warm) const {
  const OccupancyChunkIndex3D chunk_index = ObservedOccupancyGrid3D::chunkIndex(index);
  if (cursor.chunk == nullptr || !(cursor.chunk_index == chunk_index)) {
    // Node-based map: the element address stays valid across later inserts.
    cursor.chunk = std::addressof(scan_evidence[chunk_index]);
    cursor.chunk_index = chunk_index;
  }
  ScanEvidenceChunk& chunk = *cursor.chunk;
  const std::size_t bit_index = ObservedOccupancyGrid3D::localBitIndex(index);
  const std::size_t word_index = bit_index / 64U;
  const std::uint64_t bit = std::uint64_t{1U} << (bit_index % 64U);
  chunk.observed.at(word_index) |= bit;
  if (occupied) {
    chunk.occupied.at(word_index) |= bit;
  }
  if (measured) {
    chunk.measured.at(word_index) |= bit;
  }
  if (moving) {
    chunk.moving.at(word_index) |= bit;
  }
  if (warm) {
    chunk.warm.at(word_index) |= bit;
  }
}

std::size_t ObstacleMemory3D::forgetDynamicVolumes(
    const std::span<const DynamicAgentLidarVolume> volumes) {
  const GridBounds3D& bounds = grid_.bounds();
  std::size_t forgotten_voxels{0U};
  for (const DynamicAgentLidarVolume& volume : volumes) {
    if (!validVolume(volume)) {
      continue;
    }
    const auto cell_index = [&](const double coordinate, const double origin) noexcept {
      return static_cast<int>(std::floor((coordinate - origin) / bounds.resolution_m));
    };
    const int minimum_x =
        std::max(0, cell_index(volume.position.x - volume.radius_m, bounds.origin_x));
    const int maximum_x =
        std::min(bounds.width_cells - 1,
                 cell_index(volume.position.x + volume.radius_m, bounds.origin_x));
    const int minimum_y =
        std::max(0, cell_index(volume.position.y - volume.radius_m, bounds.origin_y));
    const int maximum_y =
        std::min(bounds.height_cells - 1,
                 cell_index(volume.position.y + volume.radius_m, bounds.origin_y));
    const int minimum_z = std::max(
        0, cell_index(volume.position.z - volume.lower_extent_m, bounds.origin_z));
    const int maximum_z = std::min(
        bounds.depth_cells - 1,
        cell_index(volume.position.z + volume.upper_extent_m, bounds.origin_z));
    if (minimum_x > maximum_x || minimum_y > maximum_y || minimum_z > maximum_z) {
      continue;
    }
    for (int z = minimum_z; z <= maximum_z; ++z) {
      for (int y = minimum_y; y <= maximum_y; ++y) {
        for (int x = minimum_x; x <= maximum_x; ++x) {
          const GridIndex3D cell{x, y, z};
          if (!cellIntersectsVolume(bounds, cell, volume)) {
            continue;
          }
          const OccupancyChunkIndex3D chunk_index =
              ObservedOccupancyGrid3D::chunkIndex(cell);
          const auto evidence = evidence_.find(chunk_index);
          if (evidence != evidence_.end()) {
            evidence->second.scores.at(ObservedOccupancyGrid3D::localBitIndex(cell)) =
                0;
          }
          if (grid_.state(cell) == ObservedVoxelState::kUnknown) {
            continue;
          }
          static_cast<void>(grid_.setState(cell, ObservedVoxelState::kUnknown));
          dirty_chunks_[chunk_index] = true;
          ++forgotten_voxels;
        }
      }
    }
  }
  if (forgotten_voxels > 0U) {
    ++revision_;
  }
  return forgotten_voxels;
}

std::size_t ObstacleMemory3D::seed(const OccupancyGrid3D& prior) {
  const GridBounds3D& bounds = prior.bounds();
  const int chunk = OccupancyGrid3D::kChunkSize;
  std::size_t laid{0U};
  for (int chunk_z = 0; chunk_z * chunk < bounds.depth_cells; ++chunk_z) {
    for (int chunk_y = 0; chunk_y * chunk < bounds.height_cells; ++chunk_y) {
      for (int chunk_x = 0; chunk_x * chunk < bounds.width_cells; ++chunk_x) {
        const OccupancyChunkIndex3D prior_chunk{chunk_x, chunk_y, chunk_z};
        const OccupancyGrid3D::Chunk* const words = prior.findChunk(prior_chunk);
        if (words == nullptr) {
          continue;
        }
        for (std::size_t word_index = 0U; word_index < words->size(); ++word_index) {
          std::uint64_t remaining = words->at(word_index);
          while (remaining != 0U) {
            const std::size_t bit_offset =
                static_cast<std::size_t>(std::countr_zero(remaining));
            remaining &= remaining - 1U;
            // The map's cell by its centre: the two lattices need not share
            // an origin.
            const std::optional<GridIndex3D> cell = grid_.worldToCell(prior.cellCenter(
                cellFromChunkBit(prior_chunk, word_index * 64U + bit_offset)));
            if (!cell.has_value() ||
                grid_.state(*cell) != ObservedVoxelState::kUnknown) {
              continue;
            }
            const OccupancyChunkIndex3D chunk_index =
                ObservedOccupancyGrid3D::chunkIndex(*cell);
            EvidenceChunk& evidence = evidence_[chunk_index];
            const std::size_t bit_index = ObservedOccupancyGrid3D::localBitIndex(*cell);
            evidence.scores.at(bit_index) = static_cast<double>(config_.occupied_score);
            evidence.confirmations.at(bit_index) = kYoungConfirmations + 1U;
            static_cast<void>(grid_.setState(*cell, ObservedVoxelState::kOccupied));
            dirty_chunks_[chunk_index] = true;
            ++laid;
          }
        }
      }
    }
  }
  if (laid > 0U) {
    ++revision_;
  }
  return laid;
}

void ObstacleMemory3D::reset() {
  grid_.clear();
  evidence_.clear();
  moving_.clear();
  tracker_.clear();
  left_.clear();
  followed_bodies_.clear();
  followed_warm_ms_.clear();
  followed_marked_at_.clear();
  held_places_.clear();
  enveloped_bodies_.clear();
  stepping_clusters_.clear();
  unread_places_.clear();
  followed_ms_ = 0;
  swept_.clear();
  dirty_chunks_.clear();
  last_evidence_stamp_ns_ = 0;
  decay_epoch_ns_ = 0;
  ++revision_;
  full_reset_pending_ = true;
}

const ObservedOccupancyGrid3D& ObstacleMemory3D::grid() const noexcept {
  return grid_;
}

std::uint64_t ObstacleMemory3D::revision() const noexcept {
  return revision_;
}

ObstacleMemory3DChanges ObstacleMemory3D::takeChanges() {
  ObstacleMemory3DChanges changes;
  changes.revision = revision_;
  changes.full_reset = std::exchange(full_reset_pending_, false);
  changes.dirty_chunks.reserve(dirty_chunks_.size());
  for (const auto& [index, unused] : dirty_chunks_) {
    static_cast<void>(unused);
    changes.dirty_chunks.push_back(index);
  }
  std::ranges::sort(changes.dirty_chunks, [](const OccupancyChunkIndex3D& first,
                                             const OccupancyChunkIndex3D& second) {
    if (first.z != second.z) {
      return first.z < second.z;
    }
    if (first.y != second.y) {
      return first.y < second.y;
    }
    return first.x < second.x;
  });
  dirty_chunks_.clear();
  return changes;
}

void ObstacleMemory3D::applyChunkEvidence(const OccupancyChunkIndex3D chunk_index,
                                          const ScanEvidenceChunk& chunk_evidence,
                                          const std::int64_t now_ms,
                                          ObstacleMemory3DStats& stats) {
  const double decay_ms_per_confirmation =
      1000.0 * config_.decay_seconds_per_confirmation;
  const double hit_delta = static_cast<double>(config_.hit_weight);
  const double miss_delta = -static_cast<double>(config_.miss_weight);
  const auto minimum_score = static_cast<double>(config_.minimum_score);
  const auto maximum_score = static_cast<double>(config_.maximum_score);
  EvidenceChunk* scores{nullptr};
  const ObservedOccupancyGrid3D::Chunk* grid_chunk = grid_.findChunk(chunk_index);
  bool chunk_dirty{false};
  // The moving layer's voxels of this chunk (K65): looked up once a chunk.
  const auto held_chunk = moving_.find(chunk_index);
  MovingChunk* held = held_chunk != moving_.end() ? &held_chunk->second : nullptr;
  for (std::size_t word_index = 0U; word_index < OccupancyGrid3D::kWordsPerChunk;
       ++word_index) {
    std::uint64_t remaining = chunk_evidence.observed.at(word_index);
    const std::uint64_t occupied_word = chunk_evidence.occupied.at(word_index);
    const std::uint64_t measured_word = chunk_evidence.measured.at(word_index);
    const std::uint64_t moving_word = chunk_evidence.moving.at(word_index);
    while (remaining != 0U) {
      const std::size_t bit_offset =
          static_cast<std::size_t>(std::countr_zero(remaining));
      remaining &= remaining - 1U;
      const std::size_t bit_index = word_index * 64U + bit_offset;
      const std::uint64_t bit = std::uint64_t{1U} << bit_offset;
      const bool occupied = (occupied_word & bit) != 0U;
      // A warm body laid by its size (K64) is a mark for the bodies' reading:
      // no return measured it, and it is no occupancy of the grid's.
      if (occupied && (measured_word & bit) == 0U &&
          (chunk_evidence.warm.at(word_index) & bit) != 0U) {
        continue;
      }
      stats.occupied_voxel_updates += occupied ? 1U : 0U;
      stats.free_voxel_updates += occupied ? 0U : 1U;
      const GridIndex3D cell = cellFromChunkBit(chunk_index, bit_index);
      if (!grid_.contains(cell)) {
        continue;
      }
      if (scores == nullptr) {
        scores = std::addressof(evidence_[chunk_index]);
      }
      const bool in_layer = held != nullptr && (held->held.at(word_index) & bit) != 0U;
      // A column's foot in the scan that first shows it: a hit in a voxel
      // observed free, under a hit this scan holds as moving. Its neighbours
      // are the floor's, so it is ordinary by the voxel's own state, and a
      // column the scans show once left it behind (r3521: lone cells half a
      // metre over the floor along the walk, 5 to 7 s old).
      const std::size_t over_index =
          bit_index + static_cast<std::size_t>(OccupancyGrid3D::kChunkSize) *
                          static_cast<std::size_t>(OccupancyGrid3D::kChunkSize);
      const bool foot = occupied && !in_layer &&
                        over_index < OccupancyGrid3D::kVoxelsPerChunk &&
                        (chunk_evidence.moving.at(over_index / 64U) &
                         (std::uint64_t{1U} << (over_index % 64U))) != 0U &&
                        grid_.state(cell) == ObservedVoxelState::kFree;
      if (occupied && ((moving_word & bit) != 0U || in_layer || foot) &&
          (in_layer || !tallerThanABody(cell))) {
        // Moving evidence: occupied at once, at the state's threshold and with
        // no confirmations built up, so that nothing of it outlives the layer.
        if (held == nullptr) {
          held = &moving_[chunk_index];
        }
        if (!in_layer) {
          held->held.at(word_index) |= bit;
          ++held->count;
          held->since_ms.at(bit_index) = static_cast<std::int32_t>(now_ms);
        }
        held->last_ms.at(bit_index) = static_cast<std::int32_t>(now_ms);
        scores->scores.at(bit_index) = static_cast<double>(config_.occupied_score);
        scores->confirmations.at(bit_index) = 0U;
        ++stats.moving_hits;
        if (grid_.state(cell) != ObservedVoxelState::kOccupied) {
          static_cast<void>(grid_.setState(cell, ObservedVoxelState::kOccupied));
          grid_chunk = grid_.findChunk(chunk_index);
          chunk_dirty = true;
          ++stats.state_transitions;
        }
        if (grid_.setUnobservable(cell, false)) {
          grid_chunk = grid_.findChunk(chunk_index);
          chunk_dirty = true;
        }
        continue;
      }
      if (!occupied && in_layer) {
        // A free ray through a moving voxel: the body is gone from it.
        left_.push_back(cell);
        held->held.at(word_index) &= ~bit;
        --held->count;
        scores->scores.at(bit_index) = 0.0;
        scores->confirmations.at(bit_index) = 0U;
        ++stats.moving_cleared;
        if (grid_.state(cell) != ObservedVoxelState::kUnknown) {
          static_cast<void>(grid_.setState(cell, ObservedVoxelState::kUnknown));
          grid_chunk = grid_.findChunk(chunk_index);
          chunk_dirty = true;
          ++stats.state_transitions;
        }
        continue;
      }
      const double after_score =
          std::clamp(scores->scores.at(bit_index) + (occupied ? hit_delta : miss_delta),
                     minimum_score, maximum_score);
      scores->scores.at(bit_index) = after_score;
      if (occupied) {
        std::uint16_t& confirmations = scores->confirmations.at(bit_index);
        confirmations =
            static_cast<std::uint16_t>(std::min<int>(confirmations + 1, 65535));
        scores->confirmed_at_ms.at(bit_index) =
            static_cast<std::int32_t>(std::clamp<std::int64_t>(
                now_ms, 0, std::numeric_limits<std::int32_t>::max()));
        if (decay_ms_per_confirmation > 0.0) {
          scores->next_decay_ms = std::min(
              scores->next_decay_ms,
              now_ms + static_cast<std::int64_t>(decay_ms_per_confirmation *
                                                 static_cast<double>(confirmations)));
        }
      }
      const ObservedVoxelState before =
          grid_chunk != nullptr
              ? ObservedOccupancyGrid3D::chunkState(*grid_chunk, bit_index)
              : ObservedVoxelState::kUnknown;
      // Schmitt-trigger classification: a voxel enters the occupied or free
      // state when its score crosses that state's threshold and keeps its state
      // while the score stays between the thresholds. Without the hysteresis a
      // wall surface voxel that collects one hit and a few grazing misses per
      // scan flips its state every scan, and every consumer of occupied
      // evidence re-validates the same geometry at the scan rate.
      ObservedVoxelState after = before;
      if (after_score >= config_.occupied_score) {
        after = ObservedVoxelState::kOccupied;
      } else if (after_score <= config_.free_score) {
        after = ObservedVoxelState::kFree;
      }
      if (after == ObservedVoxelState::kFree) {
        scores->confirmations.at(bit_index) = 0U;
      }
      if (before != after) {
        static_cast<void>(grid_.setState(cell, after));
        // The first observed voxel of a chunk materializes it.
        grid_chunk = grid_.findChunk(chunk_index);
        chunk_dirty = true;
        ++stats.state_transitions;
      }
      // An occupancy that only the dark the sensor looked into put there is
      // observed unobservable (specification K14) until a measured return
      // hits it: then it is a surface, and stays one while it is occupied.
      if (after == ObservedVoxelState::kOccupied && occupied) {
        const bool measured = (measured_word & (std::uint64_t{1U} << bit_offset)) != 0U;
        if (grid_.setUnobservable(cell, !measured &&
                                            (before != ObservedVoxelState::kOccupied ||
                                             grid_.isUnobservable(cell)))) {
          grid_chunk = grid_.findChunk(chunk_index);
          chunk_dirty = true;
        }
      }
    }
  }
  if (chunk_dirty) {
    dirty_chunks_[chunk_index] = true;
  }
}

void ObstacleMemory3D::decayUnconfirmed(const std::int64_t now_ms,
                                        ObstacleMemory3DStats& stats) {
  const double decay_ms_per_confirmation =
      1000.0 * config_.decay_seconds_per_confirmation;
  for (auto& [chunk_index, chunk] : evidence_) {
    if (chunk.next_decay_ms > now_ms) {
      continue;
    }
    std::int64_t next_decay_ms = std::numeric_limits<std::int64_t>::max();
    bool chunk_dirty{false};
    for (std::size_t bit_index = 0U; bit_index < OccupancyGrid3D::kVoxelsPerChunk;
         ++bit_index) {
      const std::uint16_t confirmations = chunk.confirmations.at(bit_index);
      if (confirmations == 0U) {
        continue;
      }
      const std::int64_t decay_at_ms =
          static_cast<std::int64_t>(chunk.confirmed_at_ms.at(bit_index)) +
          static_cast<std::int64_t>(decay_ms_per_confirmation *
                                    static_cast<double>(confirmations));
      if (decay_at_ms > now_ms) {
        next_decay_ms = std::min(next_decay_ms, decay_at_ms);
        continue;
      }
      chunk.confirmations.at(bit_index) = 0U;
      chunk.scores.at(bit_index) = 0.0;
      const GridIndex3D cell = cellFromChunkBit(chunk_index, bit_index);
      if (grid_.contains(cell) && grid_.state(cell) == ObservedVoxelState::kOccupied) {
        static_cast<void>(grid_.setState(cell, ObservedVoxelState::kUnknown));
        chunk_dirty = true;
        ++stats.decayed_voxels;
        ++stats.state_transitions;
      }
    }
    chunk.next_decay_ms = next_decay_ms;
    if (chunk_dirty) {
      dirty_chunks_[chunk_index] = true;
    }
  }
  decayed_voxel_total_ += stats.decayed_voxels;
}

const std::vector<MovingBody3D>& ObstacleMemory3D::movingBodies() const noexcept {
  return followed_bodies_;
}

const std::vector<MovingBody3D>& ObstacleMemory3D::steppingClusters() const noexcept {
  return stepping_clusters_;
}

std::size_t ObstacleMemory3D::decayedVoxelTotal() const noexcept {
  return decayed_voxel_total_;
}

void ObstacleMemory3D::integrateRay(const Point3& origin, const LidarBeam3D& beam,
                                    const double maximum_range_m,
                                    ScanEvidence& scan_evidence,
                                    ObstacleMemory3DStats& stats) const {
  const double norm = vectorNorm(beam.direction_map);
  const Vec3 direction{beam.direction_map.x / norm, beam.direction_map.y / norm,
                       beam.direction_map.z / norm};
  const double used_range = std::min(beam.range_m, maximum_range_m);
  const Point3 endpoint{origin.x + used_range * direction.x,
                        origin.y + used_range * direction.y,
                        origin.z + used_range * direction.z};
  const bool hit_within_range = beam.hit && beam.range_m <= maximum_range_m;
  const std::optional<GridIndex3D> hit_cell =
      hit_within_range ? grid_.worldToCell(endpoint) : std::nullopt;
  if (hit_within_range && !hit_cell.has_value()) {
    ++stats.outside_endpoints;
  }
  ScanEvidenceCursor cursor;
  if (beam.surface_only) {
    if (hit_cell.has_value()) {
      // A warm body laid by its size (K64) is the layer's as a measured
      // return on it is.
      const bool warm = config_.moving_life_s > 0.0 && beam.warm_body;
      recordScanEvidence(*hit_cell, true, false, scan_evidence, cursor, warm, warm);
    }
    return;
  }
  // A ray within kGrazingSine of one of the grid's planes (15 degrees)
  // crosses a voxel it does not end in without telling whether a surface
  // parallel to that plane lies in the voxel under or beside its path: it
  // carves no occupied voxel that lies in such a surface (specification
  // K42), a surface being read from the voxel's neighbours (none occupied
  // along the plane's normal, two or more occupied in the plane). From a
  // hover the rays grazing a floor hit it in rings a row apart and carved
  // the voxels between the rings in seconds, and the memory's floor became
  // a sieve the planner routed under (r1546) and item 19's proof leaked
  // through (r1564, r1566: the proof held one sample).
  constexpr double kGrazingSine{0.259};
  const std::array<double, 3> along{std::abs(direction.x), std::abs(direction.y),
                                    std::abs(direction.z)};
  const bool grazing = std::min({along[0], along[1], along[2]}) < kGrazingSine;
  const auto occupiedAt = [this](const GridIndex3D cell, const int dx, const int dy,
                                 const int dz) {
    const GridIndex3D near{cell.x + dx, cell.y + dy, cell.z + dz};
    return grid_.contains(near) && grid_.isOccupied(near);
  };
  const auto inGrazedSurface = [&](const GridIndex3D cell) {
    for (std::size_t axis = 0U; axis < 3U; ++axis) {
      if (along.at(axis) >= kGrazingSine) {
        continue;
      }
      // The unit steps along the normal and along the two axes in the plane.
      constexpr std::array<std::array<int, 3>, 3> kUnit{
          {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
      const std::array<int, 3>& normal = kUnit.at(axis);
      if (occupiedAt(cell, normal[0], normal[1], normal[2]) ||
          occupiedAt(cell, -normal[0], -normal[1], -normal[2])) {
        continue;
      }
      int in_plane{0};
      for (std::size_t other = 0U; other < 3U; ++other) {
        if (other == axis) {
          continue;
        }
        const std::array<int, 3>& step = kUnit.at(other);
        in_plane += occupiedAt(cell, step[0], step[1], step[2]) ? 1 : 0;
        in_plane += occupiedAt(cell, -step[0], -step[1], -step[2]) ? 1 : 0;
      }
      if (in_plane >= 2) {
        return true;
      }
    }
    return false;
  };
  // A surface the memory holds, for a free ray that ends at one: a measured
  // occupancy outside the moving layer with another beside it (a surface has
  // extent; a lone voxel is a return's noise, and the dark is not a surface).
  const auto measuredOccupancy = [this](const GridIndex3D cell) {
    return grid_.contains(cell) && grid_.isOccupied(cell) &&
           !grid_.isUnobservable(cell) && !heldMoving(cell);
  };
  const auto heldSurface = [&](const GridIndex3D cell) {
    if (!measuredOccupancy(cell)) {
      return false;
    }
    for (int dz = -1; dz <= 1; ++dz) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if ((dx != 0 || dy != 0 || dz != 0) &&
              measuredOccupancy({cell.x + dx, cell.y + dy, cell.z + dz})) {
            return true;
          }
        }
      }
    }
    return false;
  };
  bool behind_surface{false};
  visitIntersectedGridCells(grid_, origin, endpoint, [&](const GridIndex3D cell) {
    if (!hit_cell.has_value() || cell != *hit_cell) {
      if (behind_surface) {
        return;
      }
      behind_surface = config_.free_rays_end_at_surfaces && heldSurface(cell);
      stats.rays_ended_at_surface += behind_surface ? 1U : 0U;
      // A voxel the layer holds is kept from the grazing rays as any surface
      // is (r3061: wall voxels the layer had taken were carved away by the
      // rays along the wall, and the vehicle met the wall at 4 m/s); a body's
      // trail seen by grazing rays alone is unobserved to the layer and
      // expires with its life.
      if (grazing && grid_.isOccupied(cell) && inGrazedSurface(cell)) {
        ++stats.grazed_surface_voxels;
        return;
      }
      recordScanEvidence(cell, false, false, scan_evidence, cursor);
    }
  });
  if (hit_cell.has_value()) {
    const bool moving =
        config_.moving_life_s > 0.0 && (beam.warm_body || movingEvidenceAt(*hit_cell));
    recordScanEvidence(*hit_cell, true, true, scan_evidence, cursor, moving,
                       moving && beam.warm_body);
  }
}

} // namespace drone_city_nav

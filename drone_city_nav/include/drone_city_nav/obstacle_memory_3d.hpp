#pragma once

#include "drone_city_nav/moving_body_tracker_3d.hpp"
#include "drone_city_nav/observed_occupancy_grid_3d.hpp"
#include "drone_city_nav/tracked_agent_lidar_filter.hpp"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

namespace drone_city_nav {

struct LidarBeam3D {
  Vec3 direction_map{};
  double range_m{0.0};
  bool hit{false};
  bool valid{false};
  // A reconstructed surface sample: occupied evidence at the endpoint only.
  // No beam travelled to it, so it carries no free-space evidence.
  bool surface_only{false};
  // A return on a body the thermal core sights as warm (roadmap item 21,
  // specification K64): moving evidence.
  bool warm_body{false};
};

// The frame of the sensor that reads bodies (the thermal core, K64) at a scan:
// a body standing with its upper half inside it, within its range and with
// nothing the memory holds between, would have been read. Nought of range is
// no frame.
struct BodyReadingView3D {
  Point3 origin_map{};
  // The sensor's axis and two unit axes square to it and to each other.
  Vec3 forward_map{};
  Vec3 across_map{};
  Vec3 up_map{};
  double half_across_rad{0.0};
  double half_updown_rad{0.0};
  double range_m{0.0};
};

struct LidarScan3DView {
  Point3 origin_map{};
  std::span<const LidarBeam3D> beams{};
  // ROS acquisition time of this physical observation. A non-positive value
  // preserves the single-observation behaviour used by timestamp-less inputs.
  std::int64_t acquisition_stamp_ns{0};
  BodyReadingView3D body_view{};
  // How far this scan's returns are placed, where that is nearer than the
  // configuration's range (a scan taken under a roof, K88); nought: the
  // configuration's.
  double maximum_range_m{0.0};
};

struct ObstacleMemory3DConfig {
  double maximum_range_m{35.0};
  double minimum_range_m{0.2};
  int scan_stride{1};
  int hit_weight{4};
  int miss_weight{1};
  int minimum_score{-8};
  int maximum_score{12};
  int occupied_score{3};
  int free_score{-1};
  // Intervals are retained for diagnostics and stale-order rejection only.
  // Every integrated scan contributes exactly one physical observation.
  double nominal_evidence_interval_s{0.1};
  double maximum_evidence_interval_s{0.5};
  // Roadmap item 17 stage 8: an occupied voxel not confirmed for this long
  // per confirmation it has collected returns to unknown, which is free. A
  // wall seen a thousand times outlives any flight; a trail seen three times
  // is gone in seconds, and a surface the vehicle comes back to is seen and
  // confirmed again. Zero keeps every occupancy for the flight.
  double decay_seconds_per_confirmation{0.0};
  // Roadmap item 21, specification K65: the moving layer. A measured hit the
  // thermal core marks a warm body's, or one in a voxel the memory holds
  // observed free with no ordinary occupancy beside it (an occupancy that
  // appeared where free space had been observed), is moving evidence: the
  // voxel is occupied at once, cleared by the first free ray through it,
  // gone unobserved after `moving_life_s`, and an ordinary occupancy once
  // it has been hit every scan for `moving_stand_s` (a body that stood).
  // Nought turns the layer off: every hit is an ordinary one.
  double moving_life_s{3.0};
  double moving_stand_s{5.0};
  // Specification K66: a body the layer holds and follows moving sweeps the
  // volume its measured velocity carries it through in this time; the swept
  // voxels are occupied between scans, so the planner keeps out of where the
  // body is going. Nought sweeps nothing. The bodies are followed by
  // `MovingBodyTracker3D`: a body is the one last seen within the matching
  // distance, and a cluster under the least size is a return, not a body.
  double moving_sweep_s{1.5};
  // The sweep is a person's reach wider and taller than the body's voxels
  // (an arm, a step aside, a raised hand): r3065 and r3066 passed 0.4 to
  // 0.6 m over the body's head, which the footprint's own clearance allows.
  double moving_reach_m{0.5};
  double moving_match_m{1.0};
  std::size_t moving_least_voxels{4U};
  // A free ray ends at a surface the memory holds: the voxel it crosses there
  // takes the ray's miss, so a surface that is gone is still freed by what
  // sees through it, and the voxels behind it take nothing. For a sensor
  // whose range errs by voxels (the stereo pair: a matcher's outlier puts a
  // return metres behind the surface it saw): the pair's rays carved free
  // voxels under a floor it held occupied, over half its area 0.6 m down and
  // to 1.4 m (r3212), and the survey's frontier was the sheet of them.
  bool free_rays_end_at_surfaces{false};
  // The threads a scan's rays are traced on (specification K75). A ray reads
  // the memory as it stood before the scan and writes only the scan's own
  // evidence, so each thread traces its share of the beams into evidence of
  // its own, and the shares are joined by OR before any voxel changes: the
  // memory is the one a single thread makes.
  int integration_threads{1};
};

// An occupancy confirmed this often at most is young: a second of a sensor's
// scans. A body stands in a voxel for less as it walks; a surface the vehicle
// looks at collects more within its first seconds in view.
inline constexpr std::uint16_t kYoungConfirmations{10U};

struct ObstacleMemory3DStats {
  std::size_t source_beams{0U};
  std::size_t processed_beams{0U};
  std::size_t hit_beams{0U};
  std::size_t miss_beams{0U};
  std::size_t surface_beams{0U};
  std::size_t invalid_beams{0U};
  std::size_t free_voxel_updates{0U};
  std::size_t occupied_voxel_updates{0U};
  std::size_t state_transitions{0U};
  // Occupied voxels this scan returned to unknown for want of confirmation.
  std::size_t decayed_voxels{0U};
  // The moving layer (K65) this scan: hits held as moving, voxels cleared by
  // a free ray, gone unobserved, become ordinary; and the voxels it holds.
  std::size_t moving_hits{0U};
  std::size_t moving_cleared{0U};
  std::size_t moving_expired{0U};
  std::size_t moving_promoted{0U};
  // Ordinary occupancies handed to the layer by a neighbour that turned free
  // young (a body first seen where nothing had been observed).
  std::size_t moving_joined{0U};
  std::size_t moving_voxels{0U};
  // The bodies followed after the scan (K66) and the voxels their sweep
  // laid.
  std::size_t followed_bodies{0U};
  std::size_t swept_voxels{0U};
  // What the following stood on this scan: the voxels a warm body's returns
  // hit (K64) and the clusters of a body's size.
  std::size_t warm_voxels{0U};
  std::size_t body_clusters{0U};
  std::size_t outside_endpoints{0U};
  // The voxels of a surface the grazing rays left uncarved (K42) and the
  // free rays ended at a surface the memory holds (K72), this scan.
  std::size_t grazed_surface_voxels{0U};
  std::size_t rays_ended_at_surface{0U};
  // The integration's stages on the wall clock: the rays' trace, the
  // evidence's application to the voxels, and the decay with the moving layer.
  double trace_ms{0.0};
  double apply_ms{0.0};
  double layers_ms{0.0};
  double evidence_interval_s{0.0};
  bool stale_acquisition{false};
};

struct ObstacleMemory3DChanges {
  std::uint64_t revision{0U};
  std::vector<OccupancyChunkIndex3D> dirty_chunks;
  bool full_reset{false};
};

// The obstacle memory: a probabilistic 3D voxel occupancy grid (occupancy
// mapping in the manner of OctoMap), scored by hits and free-ray misses.
class ObstacleMemory3D {
public:
  ObstacleMemory3D(const GridBounds3D& bounds, ObstacleMemory3DConfig config = {});

  [[nodiscard]] ObstacleMemory3DStats integrateScan(const LidarScan3DView& scan);
  // Lays an earlier flight's map into the memory as its first content
  // (roadmap item 11): every occupied cell of the map that the memory holds
  // unknown becomes an ordinary occupancy at the occupied threshold, old
  // enough to be a surface and not a body. The scans then decide by the
  // memory's own law: a hit confirms the cell, the free rays of four scans
  // through it free it. Returns the cells laid.
  std::size_t seed(const OccupancyGrid3D& prior);
  [[nodiscard]] std::size_t
  forgetDynamicVolumes(std::span<const DynamicAgentLidarVolume> volumes);
  void reset();

  [[nodiscard]] const ObservedOccupancyGrid3D& grid() const noexcept;
  [[nodiscard]] std::uint64_t revision() const noexcept;
  [[nodiscard]] ObstacleMemory3DChanges takeChanges();
  [[nodiscard]] std::size_t decayedVoxelTotal() const noexcept;
  // The bodies the moving layer follows (K66), as of the last scan.
  [[nodiscard]] const std::vector<MovingBody3D>& movingBodies() const noexcept;
  // The clusters of the last scan seen to move that the planner does not
  // read, for the log.
  [[nodiscard]] const std::vector<MovingBody3D>& steppingClusters() const noexcept;
  // Of those, the places the thermal core's frame did not hold in the last
  // scan and a turn of the heading would bring into it: the look they are
  // owed (K87).
  [[nodiscard]] const std::vector<Point3>& unreadPlaces() const noexcept;

private:
  struct ScanEvidenceChunk {
    OccupancyGrid3D::Chunk observed{};
    OccupancyGrid3D::Chunk occupied{};
    // Hit by a return the sensor measured, not by a surface sample or the
    // dark it looked into (specification K14).
    OccupancyGrid3D::Chunk measured{};
    // Hit as moving evidence (K65).
    OccupancyGrid3D::Chunk moving{};
    // Hit by a return the thermal core sighted a warm body in (K64).
    OccupancyGrid3D::Chunk warm{};
  };

  // The moving layer's voxels of a chunk: when each was first held and last
  // hit, in milliseconds of the confirmations' clock.
  struct MovingChunk {
    OccupancyGrid3D::Chunk held{};
    std::array<std::int32_t, OccupancyGrid3D::kVoxelsPerChunk> since_ms{};
    std::array<std::int32_t, OccupancyGrid3D::kVoxelsPerChunk> last_ms{};
    std::size_t count{0U};
  };

  using ScanEvidence = std::unordered_map<OccupancyChunkIndex3D, ScanEvidenceChunk,
                                          OccupancyChunkIndex3DHash>;

  // Consecutive cells of one ray share a chunk sixteen at a time; the cursor
  // keeps the chunk of the last recorded cell so the map is consulted only
  // when the ray crosses a chunk boundary.
  struct ScanEvidenceCursor {
    OccupancyChunkIndex3D chunk_index{};
    ScanEvidenceChunk* chunk{nullptr};
  };

  struct EvidenceChunk {
    std::array<double, OccupancyGrid3D::kVoxelsPerChunk> scores{};
    // How often each voxel was seen occupied, and when last, in milliseconds
    // since the memory's first stamped scan.
    std::array<std::uint16_t, OccupancyGrid3D::kVoxelsPerChunk> confirmations{};
    std::array<std::int32_t, OccupancyGrid3D::kVoxelsPerChunk> confirmed_at_ms{};
    // The earliest moment, on the same clock, an occupied voxel of the chunk
    // may decay.
    std::int64_t next_decay_ms{std::numeric_limits<std::int64_t>::max()};
  };

  // Applies one scan's evidence of a chunk to the scores and voxel states,
  // resolving the score chunk and the grid chunk once per chunk.
  void applyChunkEvidence(OccupancyChunkIndex3D chunk_index,
                          const ScanEvidenceChunk& chunk_evidence, std::int64_t now_ms,
                          ObstacleMemory3DStats& stats);
  // Returns the occupied voxels no longer confirmed to unknown.
  void decayUnconfirmed(std::int64_t now_ms, ObstacleMemory3DStats& stats);
  [[nodiscard]] double evidenceIntervalSeconds(const LidarScan3DView& scan,
                                               ObstacleMemory3DStats& stats);
  void recordScanEvidence(GridIndex3D index, bool occupied, bool measured,
                          ScanEvidence& scan_evidence, ScanEvidenceCursor& cursor,
                          bool moving = false, bool warm = false) const;
  // Whether a hit in this voxel is moving evidence by the voxel's state before
  // the scan (K65): the layer holds it, or it is observed free with no
  // ordinary occupancy among its 26 neighbours.
  [[nodiscard]] bool movingEvidenceAt(GridIndex3D cell) const noexcept;
  [[nodiscard]] bool heldMoving(GridIndex3D cell) const noexcept;
  [[nodiscard]] std::uint16_t confirmationsAt(GridIndex3D cell) const noexcept;
  // Whether an old ordinary occupancy, or the dark, stands among the 26
  // neighbours: the voxel is a surface's skin, not a body's.
  [[nodiscard]] bool besideOldSurface(GridIndex3D cell) const noexcept;
  [[nodiscard]] bool oldOrdinary(GridIndex3D cell) const noexcept;
  [[nodiscard]] bool oldSurfaceVoxel(GridIndex3D cell) const noexcept;
  [[nodiscard]] bool besideSurfaceOrItsSkin(GridIndex3D cell) const noexcept;
  [[nodiscard]] bool inAColumn(GridIndex3D cell) const noexcept;
  // The voxel's column stands occupied for longer than the tallest body is.
  [[nodiscard]] bool tallerThanABody(GridIndex3D cell) const noexcept;
  // The layer's voxels after a scan: the expired to unknown, the stood to
  // ordinary occupancy.
  void settleMoving(std::int64_t now_ms, ObstacleMemory3DStats& stats);
  // The bodies followed after a scan (K66): the layer's voxels and the
  // young occupancies the scan hit, clustered and matched to the bodies of
  // the scan before; a cluster that stepped is a body, its voxels held; and
  // the bodies' sweep, lifted before a scan's evidence applies and laid
  // again from the bodies followed after it.
  void liftSweep();
  void followMoving(const ScanEvidence& scan_evidence, const LidarScan3DView& scan,
                    std::int64_t now_ms, ObstacleMemory3DStats& stats);
  // Whether a look at where `body` stood, unshown by this scan, is still to
  // be had (K66): the one measure its stand's time stands still by.
  [[nodiscard]] bool lookOutstanding(const MovingBody3D& body,
                                     const ScanEvidence& scan_evidence,
                                     const LidarScan3DView& scan) const;
  // Whether the upper half of `body` (its middle and `top_level_m`) stands
  // aside of the frame of the sensor that reads bodies, where a turn of the
  // heading would bring it in: within the frame's range and its field up and
  // down.
  [[nodiscard]] static bool asideOfFrame(const MovingBody3D& body, double top_level_m,
                                         const BodyReadingView3D& view) noexcept;
  // The places and the ways the bodies followed after a scan keep (K66).
  void layPlaces(const Point3& origin, ObstacleMemory3DStats& stats);
  void holdMoving(GridIndex3D cell, std::int64_t now_ms, ObstacleMemory3DStats& stats);
  void integrateRay(const Point3& origin, const LidarBeam3D& beam,
                    double maximum_range_m, ScanEvidence& scan_evidence,
                    ObstacleMemory3DStats& stats) const;
  [[nodiscard]] static GridIndex3D cellFromChunkBit(OccupancyChunkIndex3D chunk,
                                                    std::size_t bit_index) noexcept;

  ObstacleMemory3DConfig config_{};
  ObservedOccupancyGrid3D grid_;
  std::unordered_map<OccupancyChunkIndex3D, EvidenceChunk, OccupancyChunkIndex3DHash>
      evidence_;
  std::unordered_map<OccupancyChunkIndex3D, bool, OccupancyChunkIndex3DHash>
      dirty_chunks_;
  std::unordered_map<OccupancyChunkIndex3D, MovingChunk, OccupancyChunkIndex3DHash>
      moving_;
  MovingBodyTracker3D tracker_;
  // The bodies the layer holds, of the tracker's; the planner reads these.
  // The layer's voxels a scan saw gone or that lived out the layer's life:
  // the young occupancies under each leave with it (a column's foot).
  std::vector<GridIndex3D> left_;
  std::vector<MovingBody3D> followed_bodies_;
  // When the core last marked each of them, on the confirmations' clock.
  std::vector<std::int64_t> followed_warm_ms_;
  // Where each stood then: half a metre on, its walking is a mark of its own.
  std::vector<Point3> followed_marked_at_;
  // The places laid on the last scan for the bodies whose walk is not
  // measured: a place stands still while its body's reading stays within it.
  std::vector<MovingBody3D> held_places_;
  // The bodies in whose envelopes the layer grows (K65): those, and the
  // clusters seen to move that the planner does not read.
  std::vector<MovingBody3D> enveloped_bodies_;
  std::vector<MovingBody3D> stepping_clusters_;
  std::vector<Point3> unread_places_;
  std::int64_t followed_ms_{0};
  // The voxels the sweep holds occupied and the state each had before.
  std::vector<std::pair<GridIndex3D, ObservedVoxelState>> swept_;
  std::uint64_t revision_{0U};
  std::int64_t last_evidence_stamp_ns_{0};
  // The clock of the confirmations: the first stamped scan's time.
  std::int64_t decay_epoch_ns_{0};
  std::size_t decayed_voxel_total_{0U};
  bool full_reset_pending_{true};
};

} // namespace drone_city_nav

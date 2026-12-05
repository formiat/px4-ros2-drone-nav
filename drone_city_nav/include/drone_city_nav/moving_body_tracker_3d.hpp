#pragma once

#include "drone_city_nav/types.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <vector>

namespace drone_city_nav {

// The fastest walk of the bodies the scenarios know (the goal of 2026-11-05,
// part 1: 1.0 to 1.5 m/s): what a warm body is charged while its own walk is
// not measured or its cluster not seen.
inline constexpr double kWarmBodyWalkMps{1.5};
// The tallest a body is: what stands taller is a wall's skin (r3061: skins 3
// to 5.5 m tall read as bodies walking along the walls).
inline constexpr double kTallestBodyM{2.5};
// The distance from the vehicle a body's place is kept within and owed a way
// out in (the rise's, K66); farther off it is not kept.
inline constexpr double kBodyPlaceKeptWithinM{10.0};

// Roadmap item 21, specification K66: a body the obstacle memory follows, as
// the planner reads it: where it stands, how fast its centre was measured
// moving, and its envelope.
struct MovingBody3D {
  Point3 centre_map{};
  // The horizontal velocity the body's centre was measured moving at over the
  // scans it was followed; zero while it stands (under the standing speed).
  Vec3 velocity_map_mps{};
  // The horizontal reach from the centre to the farthest of its voxels, and
  // the voxels' bottom and top.
  double radius_m{0.0};
  double bottom_m{0.0};
  double top_m{0.0};
  // How long the body has been followed.
  double age_s{0.0};
  std::size_t voxels{0U};
  // Half its voxels at least were hit, this scan, by returns the thermal core
  // sighted a warm body in (specification K64): a body by its class, before
  // it is seen to move. The memory hands the planner a body it read by its
  // class a moment ago under the same word.
  bool warm{false};
  // How long ago its cluster was last seen: nought while it is, and up to the
  // moving layer's life while the memory still holds voxels where it stood.
  double unseen_s{0.0};
  // Its cluster was seen to move since it was first followed, whatever its
  // speed reads now: at the end of a walk a body turns, and its measured
  // speed passes through nought for a few scans.
  bool moved{false};
  // Read by the core's sighting alone, where its size puts it (K64): no
  // return of a range sensor stands on it.
  bool sized{false};

  [[nodiscard]] bool moving() const noexcept {
    return velocity_map_mps.x != 0.0 || velocity_map_mps.y != 0.0;
  }
};

// The bodies the memory follows, at the stamp of the scan they were read on,
// and the places of the clusters seen to step that the core has not looked
// at (K87).
struct MovingBodyEvidence3D {
  std::int64_t stamp_ns{0};
  std::vector<MovingBody3D> bodies;
  std::vector<Point3> unread_places;
};

struct MovingBodyTrackerConfig3D {
  // A body is the body last seen within this distance of it: the fastest
  // walk the scenarios know (3 m/s) over a scan period, and the jitter of a
  // centre whose voxels come and go.
  double match_m{1.0};
  // Under this measured speed a body stands, and its velocity reads zero.
  double standing_speed_mps{0.3};
  // The share of a measured step the velocity takes in each scan: the centre
  // jitters by a voxel between scans, and a walk reads steady over a few.
  double velocity_gain{0.3};
  // A cluster smaller than this is a noise return, not a body; one reaching
  // farther than this from its centre is a surface, not a body; one lower
  // than this is a sheet of the range's noise over a far floor or ceiling, a
  // cell thick (r3027: 191 such bodies at once), not a body of a person's
  // height.
  std::size_t least_voxels{4U};
  double widest_radius_m{1.0};
  double least_height_m{1.0};
  // One taller than this is a wall's skin, not a body of a person's height.
  double tallest_m{kTallestBodyM};
};

// Follows clusters of voxels as bodies between scans: the voxels are
// clustered by 26-connectivity, each cluster is matched to the body nearest
// where it was last seen, and the body's velocity is read off its centre's
// steps once the cluster is seen to have moved: its voxels of three scans
// before, carried by the centre's displacement since (a cell at least), cover
// the voxels of this scan better than they do uncarried, by a quarter, and
// the cluster has not doubled meanwhile (three scans, not the first: a body
// the vehicle flies toward gains voxels as the range closes, r3037). A
// surface coming into view only gains voxels and covers itself uncarried; a
// surface's noise shifts no centre by a cell. A body that is not seen again
// is gone.
class MovingBodyTracker3D {
public:
  explicit MovingBodyTracker3D(const MovingBodyTrackerConfig3D& config = {});

  // The voxels this scan, by their cell indices on the grid, and those among
  // them a warm body's return hit this scan, at the scan's time on the
  // memory's clock.
  void update(std::span<const GridIndex3D> cells,
              std::span<const GridIndex3D> warm_cells, const GridBounds3D& bounds,
              std::int64_t now_ms);
  void clear();
  [[nodiscard]] const std::vector<MovingBody3D>& bodies() const noexcept;
  // The voxels of a body this scan, and the ones it had the scan before.
  [[nodiscard]] std::span<const GridIndex3D> cells(std::size_t body) const noexcept;
  [[nodiscard]] std::span<const GridIndex3D>
  previousCells(std::size_t body) const noexcept;
  // Every voxel the body has had since it was first seen, until it was seen
  // to move (512 at most): what the layer takes when it does.
  [[nodiscard]] std::span<const GridIndex3D>
  cellsSinceFirst(std::size_t body) const noexcept;

private:
  struct Reference {
    Point3 centre_map{};
    std::vector<GridIndex3D> cells;
  };

  struct Track {
    MovingBody3D body;
    Vec3 velocity_map_mps{};
    std::int64_t first_ms{0};
    std::int64_t last_ms{0};
    std::vector<GridIndex3D> cells;
    std::vector<GridIndex3D> previous_cells;
    std::vector<GridIndex3D> cells_since_first;
    // The centre and the voxels of the last scans, the oldest first.
    std::deque<Reference> recent;
    bool moved{false};
  };

  [[nodiscard]] static bool movedLately(const Track& track,
                                        std::span<const GridIndex3D> cells,
                                        double resolution_m);

  MovingBodyTrackerConfig3D config_;
  std::vector<Track> tracks_;
  std::vector<MovingBody3D> bodies_;
};

// The cells of the grid a body keeps and sweeps in `sweep_s` at its measured
// velocity: its cylinder, a person's reach wider (`reach_m`: an arm, a step
// aside) and that and a cell taller, carried along the velocity, the cells whose
// centres lie inside; a body whose walk is not measured keeps its place. The
// height, with the vehicle's own footprint over it, is what a vehicle passing
// over a head owes the body's law: passes 0.6 to 0.8 m over the head were
// held to 0 to 0.3 m/s (r3511: 101 s) or kept margins of -0.05 to +0.06 m
// (r3516, r3531, r3541), passes 1.1 m and more over it +0.26 to +1.18 m.
// Twice the reach left no way over under a ceiling of 5.5 m: every route
// over a body read 5 m off was refused for its clearance (r3570). The reach
// alone let the vehicle over the head at 0.68 to 0.87 m, a quarter metre
// over the place: -0.05 to +0.34 m, against +0.33 m and more from 1.04 m up
// (r3587 to r3609). The reach and a cell let the camera set over an oncoming
// body's head at 0.92 and 0.93 m, 0.17 m over the place, at 1.1 m/s: -0.17
// and -0.13 m (r3668, r3669); the vehicle hemmed in by the place in r3570 has
// had its way out since (r3663).
// A body laid by its size alone is read taller than it is, its silhouette
// standing along the line of sight at a range some percent short and in
// whole cells: 3.1 to 3.2 m for 2.8 to 2.9 m in three readings of five, to
// 3.6 m in one of eight (r3689). With the two cells over that the place
// stood to 4.25 m, the way over it at 4.5 m had no trajectory, and the
// vehicle, risen there, was held and turned back; its place is the reach
// taller than its reading.
// The planner's levels stand a metre apart; the one over a head under a
// 5.5 m ceiling is at 4.5 m, and the estimate's height stands 0 to 0.5 m over
// the truth. Two cells over a body read by returns, the place stood to 4.07 m
// where the estimate stood 0.37 m high, the level had 0.43 m over it, and the
// vehicle went over at 5.0 m under the ceiling at 1 m/s (r3702: 1.80 m/s for
// the flight) or not at all (r3696). A cell over it keeps the level open for
// every such height, and the vehicle is risen to the level before the body
// comes (the place reaches it from 10 m): over a head at the level, 1.3 to
// 1.8 m, not on the slope to it.
[[nodiscard]] inline double sweptTopM(const MovingBody3D& body, const double reach_m,
                                      const double resolution_m) noexcept {
  if (!(reach_m > 0.0)) {
    return body.top_m;
  }
  return body.top_m + reach_m + (body.sized ? 0.0 : resolution_m);
}

[[nodiscard]] std::vector<GridIndex3D> sweptCells3D(const MovingBody3D& body,
                                                    double sweep_s, double reach_m,
                                                    const GridBounds3D& bounds);

// The place the gaze turns to (K87): of the bodies the memory reads and its
// last scan did not show, within the distance a place is kept in, the nearest
// to the vehicle; with none of them, the nearest within that distance of the
// clusters seen to step that the core's frame did not hold (`unread`). None
// while every body is shown and no such cluster stands.
[[nodiscard]] std::optional<Point3>
unseenBodyPlace(std::span<const MovingBody3D> bodies, std::span<const Point3> unread,
                const Point3& vehicle) noexcept;

} // namespace drone_city_nav

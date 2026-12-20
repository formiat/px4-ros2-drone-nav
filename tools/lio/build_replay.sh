#!/usr/bin/env bash
# build_replay.sh [REVISION]: builds the lidar-inertial replay inside the container from the tree's sources
# (binary log/tools/replay/replay_lio) or, with a git revision, from that revision's lidar_inertial_odometry and
# point_plane_map_3d sources (binary log/tools/replay/replay_lio_REVISION), so that two revisions of the estimator
# replay the same record (a revision before the lidar set's loop closure, 2026-12-08, builds without it). Needs no
# make build: the sources depend on Eigen alone.
set -eu
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
rev=${1:-}
sources="lidar_inertial_odometry point_plane_map_3d lidar_loop_closure pose_graph_4dof"
flags=""
if [ -z "$rev" ]; then
  src=drone_city_nav/src; inc=drone_city_nav/include; out=log/tools/replay/replay_lio
else
  stage="log/tools/replay/src_$rev"; mkdir -p "$stage/src" "$stage/include/drone_city_nav"
  if ! git cat-file -e "$rev:drone_city_nav/src/lidar_loop_closure.cpp" 2>/dev/null; then
    sources="lidar_inertial_odometry point_plane_map_3d"; flags="-DREPLAY_WITHOUT_CLOSURE"
  fi
  for f in $sources; do
    git show "$rev:drone_city_nav/src/$f.cpp" > "$stage/src/$f.cpp"
    git show "$rev:drone_city_nav/include/drone_city_nav/$f.hpp" > "$stage/include/drone_city_nav/$f.hpp"
  done
  # The estimator's own map and scans, a header beside its source since 2026-12-20.
  if git cat-file -e "$rev:drone_city_nav/src/lidar_inertial_submap.hpp" 2>/dev/null; then
    git show "$rev:drone_city_nav/src/lidar_inertial_submap.hpp" > "$stage/src/lidar_inertial_submap.hpp"
  fi
  src=$stage/src; inc=$stage/include; out="log/tools/replay/replay_lio_$rev"
fi
files=""
for f in $sources; do files="$files $src/$f.cpp"; done
./scripts/container_run.sh bash -lc "cd /workspace && g++ -O2 -std=c++20 $flags -I$inc -I/usr/include/eigen3 tools/lio/replay_lio.cpp $files -o $out && echo BUILT $out"

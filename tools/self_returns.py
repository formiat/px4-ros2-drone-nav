#!/usr/bin/env python3
"""self_returns.py --set=lidar|cameras [--topic=NAME] [--grid=PATH] [--every=N] BAG GZ_POSE_CSV: what a sensor set
returns from the vehicle itself, and what the obstacle memory's self filter takes from the walls (roadmap item 43
point 4, specification K97). The cloud the memory reads (the lidar's `/lidar_3d/points` of a flight's stack bag; the
camera set's `/stereo_depth/points`, recorded by a replay: `tools/replay_stack.sh DIR RATE /stereo_depth/points`) is
moved into the body frame by the sensor's mount (`drone_city_nav/config/sensor_extrinsics.yaml`) and into the world
by the flight's true pose (`gz_pose.csv`), and every return within 1.5 m of the body's axis and 1 m of its height is
looked up in the truth grid (the urban 0.25 m grid of `log/tools/truth25` unless `--grid=` names another):

- a return with truth within 0.30 m of it is the world's;
- a return with none is the vehicle's own (or noise), wherever it was met;
- a frame whose true body centre has no truth within 2 m is flown in the open: everything it returns from within
  the cylinder is the vehicle's own, whatever the lookup says.

Printed: the lookup's own check (the share of the returns 2 to 5 m away that the truth explains: a wrong frame
shows here), the own returns' extent (the largest horizontal radius and the heights, by 0.1 m of radius), and the
world's returns by radius: how many lie inside the filter's cylinder (0.9 m, 0.5 m up and down), which the memory
never sees. `--every=N` reads one cloud in N. Run in the dev container (rosbag2_py)."""
import csv
import sys
from bisect import bisect_left
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
from validate_static_cooperative_scenario import CHUNK_SIZE, Occupancy3D  # noqa: E402

MOUNTS = {"lidar": ("lidar", "/lidar_3d/points"), "cameras": ("stereo_left", "/stereo_depth/points")}
FILTER_RADIUS_M, FILTER_UP_M, FILTER_DOWN_M = 0.9, 0.5, 0.5
NEAR_RADIUS_M, NEAR_HEIGHT_M = 1.5, 1.0
TRUTH_REACH_M = 0.30
OPEN_REACH_M = 2.0


def arguments():
    options = {"set": None, "topic": None, "grid": "log/tools/truth25/urban_r025.occupancy3d", "every": "1"}
    paths = []
    for argument in sys.argv[1:]:
        if argument.startswith("--") and "=" in argument:
            name, value = argument[2:].split("=", 1)
            options[name] = value
        else:
            paths.append(argument)
    if options["set"] not in MOUNTS or len(paths) != 2:
        sys.exit(__doc__)
    return options, Path(paths[0]), Path(paths[1])


def rotation(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Truth:
    def __init__(self, path):
        grid = Occupancy3D.load(Path(path))
        self.bounds = grid.bounds
        self.resolution = grid.bounds.resolution_m
        self.origin = np.array([grid.bounds.origin_x_m, grid.bounds.origin_y_m, grid.bounds.origin_z_m])
        self.chunks = grid.chunks
        self.known = {}

    def occupied(self, cell):
        answer = self.known.get(cell)
        if answer is None:
            i, j, k = cell
            words = self.chunks.get((i // CHUNK_SIZE, j // CHUNK_SIZE, k // CHUNK_SIZE))
            if words is None:
                answer = False
            else:
                bit = i % CHUNK_SIZE + CHUNK_SIZE * (j % CHUNK_SIZE + CHUNK_SIZE * (k % CHUNK_SIZE))
                answer = (words[bit // 64] >> (bit % 64)) & 1 == 1
            self.known[cell] = answer
        return answer

    def within(self, point, reach):
        """Whether an occupied voxel lies within `reach` of the point (the distance to the voxel's box)."""
        low = np.floor((point - reach - self.origin) / self.resolution).astype(int)
        high = np.floor((point + reach - self.origin) / self.resolution).astype(int)
        for i in range(low[0], high[0] + 1):
            dx = max(self.origin[0] + i * self.resolution - point[0], 0.0,
                     point[0] - (self.origin[0] + (i + 1) * self.resolution))
            for j in range(low[1], high[1] + 1):
                dy = max(self.origin[1] + j * self.resolution - point[1], 0.0,
                         point[1] - (self.origin[1] + (j + 1) * self.resolution))
                if dx * dx + dy * dy > reach * reach:
                    continue
                for k in range(low[2], high[2] + 1):
                    dz = max(self.origin[2] + k * self.resolution - point[2], 0.0,
                             point[2] - (self.origin[2] + (k + 1) * self.resolution))
                    if dx * dx + dy * dy + dz * dz <= reach * reach and self.occupied((i, j, k)):
                        return True
        return False


def main():
    options, bag, pose_path = arguments()
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2

    mounts = yaml.safe_load(open("drone_city_nav/config/sensor_extrinsics.yaml"))
    mount_name, default_topic = MOUNTS[options["set"]]
    topic = options["topic"] or default_topic
    mount = np.array(mounts[mount_name]["position_m"])
    if any(abs(angle) > 1.0e-9 for angle in mounts[mount_name]["rpy_rad"]):
        sys.exit(f"{mount_name} is mounted turned: this tool moves a cloud by the mount's position alone")
    base_link_height = float(mounts["base_link_height_m"])
    every = int(options["every"])

    poses = [[float(value) for value in row[:8]] for row in csv.reader(open(pose_path))]
    stamps = [pose[0] for pose in poses]
    truth = Truth(options["grid"])

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    if topic not in {entry.name for entry in reader.get_all_topics_and_types()}:
        sys.exit(f"{bag} holds no {topic}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))

    edges = np.arange(0.0, NEAR_RADIUS_M + 1.0e-9, 0.1)
    bins = len(edges) - 1
    own = np.zeros(bins, int)
    own_open = np.zeros(bins, int)
    world = np.zeros(bins, int)
    world_filtered = np.zeros(bins, int)
    own_heights = [[] for _ in range(bins)]
    own_points = []
    frames = open_frames = far_total = far_explained = clouds = 0
    while reader.has_next():
        _, data, _ = reader.read_next()
        clouds += 1
        if clouds % every:
            continue
        message = deserialize_message(data, PointCloud2)
        stamp = message.header.stamp.sec + 1.0e-9 * message.header.stamp.nanosec
        at = min(bisect_left(stamps, stamp), len(poses) - 1)
        if abs(stamps[at] - stamp) > 0.05:
            continue
        points = np.array([[p[0], p[1], p[2]] for p in
                           point_cloud2.read_points(message, field_names=("x", "y", "z"), skip_nans=True)]).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        frames += 1
        _, x, y, z, qw, qx, qy, qz = poses[at]
        centre = np.array([x, y, z + base_link_height])
        turn = rotation(qw, qx, qy, qz)
        in_open = not truth.within(centre, OPEN_REACH_M)
        open_frames += in_open
        if frames % 200 == 0:
            print(f"  {frames} frames read, sim {stamp:.0f} s", file=sys.stderr, flush=True)
        if not len(points):
            continue
        body = points + mount
        radius = np.hypot(body[:, 0], body[:, 1])
        ranges = np.linalg.norm(points, axis=1)
        far = np.flatnonzero((ranges > 2.0) & (ranges < 5.0))[::50]
        for index in far:
            far_total += 1
            far_explained += truth.within(turn @ body[index] + centre, TRUTH_REACH_M)
        near = np.flatnonzero((radius <= NEAR_RADIUS_M) & (np.abs(body[:, 2]) <= NEAR_HEIGHT_M))
        for index in near:
            slot = min(int(radius[index] / 0.1), bins - 1)
            is_world = not in_open and truth.within(turn @ body[index] + centre, TRUTH_REACH_M)
            if is_world:
                world[slot] += 1
                # The body frame here is forward-left-up: up is +z.
                if radius[index] <= FILTER_RADIUS_M and -FILTER_DOWN_M <= body[index, 2] <= FILTER_UP_M:
                    world_filtered[slot] += 1
            else:
                own[slot] += 1
                own_open[slot] += in_open
                own_heights[slot].append(body[index, 2])
                own_points.append((radius[index], body[index, 2]))

    print(f"{bag} {topic}: {frames} clouds read, {open_frames} with nothing within {OPEN_REACH_M:.0f} m of the body")
    if far_total:
        print(f"  the lookup's check: {100.0 * far_explained / far_total:.1f} percent of {far_total} returns 2 to 5 m away "
              f"have truth within {TRUTH_REACH_M:.2f} m")
    print("  radius m | own (of them in the open) | own heights m | the world's | of them inside the filter's cylinder")
    for slot in range(bins):
        heights = own_heights[slot]
        span = f"{min(heights):+.2f} to {max(heights):+.2f}" if heights else "-"
        print(f"  {edges[slot]:.1f}-{edges[slot + 1]:.1f} | {own[slot]} ({own_open[slot]}) | {span} | {world[slot]} | "
              f"{world_filtered[slot]}")
    if own_points:
        radii = np.array([point[0] for point in own_points])
        heights = np.array([point[1] for point in own_points])
        print(f"  own returns: {len(radii)}, the largest radius {radii.max():.3f} m (99.9th percentile "
              f"{np.percentile(radii, 99.9):.3f}), heights {heights.min():+.3f} to {heights.max():+.3f} m")
    else:
        print("  own returns: none")
    print(f"  the world's returns inside the filter's cylinder ({FILTER_RADIUS_M} m, {FILTER_UP_M} up, {FILTER_DOWN_M} "
          f"down): {world_filtered.sum()} of {world.sum()} within {NEAR_RADIUS_M} m")


if __name__ == "__main__":
    main()

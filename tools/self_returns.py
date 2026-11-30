#!/usr/bin/env python3
"""self_returns.py --set=lidar|cameras [--topic=NAME] [--grid=PATH] [--every=N] [--cylinder=R,UP,DOWN] BAG
[GZ_POSE_CSV]: what a sensor set returns from the vehicle itself, and what the obstacle memory's self filter takes
from the world (roadmap item 43 point 4, specification K97). The cloud the memory reads (the lidar's
`/lidar_3d/points` of a flight's stack bag; the camera set's `/stereo_depth/points`, recorded by a replay:
`tools/replay_stack.sh DIR RATE /stereo_depth/points`) is moved into the body frame at base_link, forward-left-up,
by the sensor's mount (`drone_city_nav/config/sensor_extrinsics.yaml`). `--every=N` reads one cloud in N.

Without a pose, by recurrence: the returns within 1 m of the body's axis and 0.6 m of base_link's height are put
into body-frame voxels of 0.05 m. A voxel that returns in half the clouds or more is the vehicle's structure; one
that returns in a twentieth to a half comes and goes with the vehicle (a rotor's disc, the structure's edges) or is
the ground under the standing vehicle, which shows as one layer as wide as the region and is named; the rest is the
world's. Printed by radius and by height layer, with the farthest return of the vehicle's own, and how many returns
of each kind lie inside the filter's cylinder: the configuration's (`lidar_self_filter_*` of
`drone_city_nav/config/urban_mvp.yaml`) unless `--cylinder=R,UP,DOWN` names another (the measured extent of the
vehicle's own returns with its margin is 0.45,0.15,0.30).

With the flight's true pose (`gz_pose.csv`, which a kept bag may lack), by the truth as well: every return within
1.5 m of the axis and 1 m of the height is moved into the world and looked up in the truth grid (the urban 0.25 m
grid of `log/tools/truth25` unless `--grid=` names another). A return with truth within 0.30 m is the world's; one
with none is the vehicle's own or noise; a cloud whose true body centre has no truth within 2 m is flown in the
open, and all it returns from so near is the vehicle's own. Printed: the lookup's own check (the share of the
returns 2 to 5 m away that the truth explains: a wrong frame shows here), then by radius the own returns with
their heights and the world's with how many of them the cylinder holds; and, of the world's returns between the
cylinder and 0.9 m from the axis within 0.5 m of base_link's height (with `--cylinder=0.45,0.15,0.30`: what the
cylinder of 0.9 m takes beyond the vehicle's own), how far each lies from the truth: inside a truth voxel, or within 0.05, 0.10, 0.20 or 0.30 m of one — a
return that floats before its wall meets the vehicle's path where the wall does not.

Run in the dev container (rosbag2_py); a pose kept outside the repository is copied in first."""
import csv
import sys
from bisect import bisect_left
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
from validate_static_cooperative_scenario import CHUNK_SIZE, Occupancy3D  # noqa: E402

MOUNTS = {"lidar": ("lidar", "/lidar_3d/points"), "cameras": ("stereo_left", "/stereo_depth/points")}
VOXEL_M = 0.05
REGION_RADIUS_M, REGION_HEIGHT_M = 1.0, 0.6
NEAR_RADIUS_M, NEAR_HEIGHT_M = 1.5, 1.0
TRUTH_REACH_M = 0.30
OPEN_REACH_M = 2.0


def arguments():
    options = {"set": None, "topic": None, "grid": "log/tools/truth25/urban_r025.occupancy3d", "every": "1",
               "cylinder": None}
    paths = []
    for argument in sys.argv[1:]:
        if argument.startswith("--") and "=" in argument:
            name, value = argument[2:].split("=", 1)
            options[name] = value
        else:
            paths.append(argument)
    if options["set"] not in MOUNTS or len(paths) not in (1, 2):
        sys.exit(__doc__)
    return options, Path(paths[0]), Path(paths[1]) if len(paths) == 2 else None


def rotation(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Truth:
    def __init__(self, path):
        grid = Occupancy3D.load(Path(path))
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
    if options["cylinder"]:
        filter_radius, filter_up, filter_down = (float(value) for value in options["cylinder"].split(","))
    else:
        memory = yaml.safe_load(open("drone_city_nav/config/urban_mvp.yaml"))["obstacle_memory_3d_node"]
        filter_radius, filter_up, filter_down = (memory["ros__parameters"][f"lidar_self_filter_{name}_m"]
                                                 for name in ("radius", "upward_extent", "downward_extent"))
    every = int(options["every"])

    poses = [[float(value) for value in row[:8]] for row in csv.reader(open(pose_path))] if pose_path else []
    stamps = [pose[0] for pose in poses]
    truth = Truth(options["grid"]) if pose_path else None

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    if topic not in {entry.name for entry in reader.get_all_topics_and_types()}:
        sys.exit(f"{bag} holds no {topic}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))

    def in_cylinder(radius, height):
        return (radius <= filter_radius) & (height >= -filter_down) & (height <= filter_up)

    # By recurrence: clouds a voxel returns in, the returns it holds (all, and inside the cylinder), their extent.
    voxels = {}
    edges = np.arange(0.0, NEAR_RADIUS_M + 1.0e-9, 0.1)
    bins = len(edges) - 1
    own = np.zeros(bins, int)
    own_open = np.zeros(bins, int)
    world = np.zeros(bins, int)
    world_filtered = np.zeros(bins, int)
    own_heights = [[] for _ in range(bins)]
    own_points = []
    frames = open_frames = far_total = far_explained = clouds = 0
    ring_bands = (0.0, 0.05, 0.10, 0.20, TRUTH_REACH_M)
    ring_off = np.zeros(len(ring_bands), int)
    while reader.has_next():
        _, data, _ = reader.read_next()
        clouds += 1
        if clouds % every:
            continue
        message = deserialize_message(data, PointCloud2)
        stamp = message.header.stamp.sec + 1.0e-9 * message.header.stamp.nanosec
        at = min(bisect_left(stamps, stamp), len(poses) - 1) if poses else 0
        if poses and abs(stamps[at] - stamp) > 0.05:
            continue
        points = np.array([[p[0], p[1], p[2]] for p in
                           point_cloud2.read_points(message, field_names=("x", "y", "z"), skip_nans=True)]).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        frames += 1
        if frames % 200 == 0:
            print(f"  {frames} clouds read, sim {stamp:.0f} s", file=sys.stderr, flush=True)
        body = points + mount
        radius = np.hypot(body[:, 0], body[:, 1])
        region = (radius <= REGION_RADIUS_M) & (np.abs(body[:, 2]) <= REGION_HEIGHT_M)
        cells = np.floor(body[region] / VOXEL_M).astype(int)
        held = in_cylinder(radius[region], body[region][:, 2])
        seen = set()
        for cell, reach, height, inside in zip(map(tuple, cells), radius[region], body[region][:, 2], held):
            entry = voxels.get(cell)
            if entry is None:
                entry = voxels[cell] = [0, 0, 0, reach, height, height]
            if cell not in seen:
                seen.add(cell)
                entry[0] += 1
            entry[1] += 1
            entry[2] += int(inside)
            entry[3] = max(entry[3], reach)
            entry[4] = min(entry[4], height)
            entry[5] = max(entry[5], height)
        if not poses or not len(points):
            continue
        _, x, y, z, qw, qx, qy, qz = poses[at]
        centre = np.array([x, y, z + base_link_height])
        turn = rotation(qw, qx, qy, qz)
        in_open = not truth.within(centre, OPEN_REACH_M)
        open_frames += in_open
        ranges = np.linalg.norm(points, axis=1)
        for index in np.flatnonzero((ranges > 2.0) & (ranges < 5.0))[::50]:
            far_total += 1
            far_explained += truth.within(turn @ body[index] + centre, TRUTH_REACH_M)
        for index in np.flatnonzero((radius <= NEAR_RADIUS_M) & (np.abs(body[:, 2]) <= NEAR_HEIGHT_M)):
            slot = min(int(radius[index] / 0.1), bins - 1)
            if not in_open and truth.within(turn @ body[index] + centre, TRUTH_REACH_M):
                world[slot] += 1
                held_by_cylinder = bool(in_cylinder(radius[index], body[index, 2]))
                world_filtered[slot] += held_by_cylinder
                if not held_by_cylinder and radius[index] <= 0.9 and abs(body[index, 2]) <= 0.5:
                    place = turn @ body[index] + centre
                    ring_off[next(band for band, reach in enumerate(ring_bands) if truth.within(place, reach))] += 1
            else:
                own[slot] += 1
                own_open[slot] += in_open
                own_heights[slot].append(body[index, 2])
                own_points.append((radius[index], body[index, 2]))

    print(f"{bag} {topic}: {frames} clouds read; the filter's cylinder {filter_radius} m, {filter_up} up, "
          f"{filter_down} down")
    # The kinds: 0 the structure, 1 what comes and goes, 2 the rest; the ground under the standing vehicle is a
    # layer of kind 0 or 1 that reaches as far as the region does.
    kind_of = {cell: 0 if entry[0] >= 0.5 * frames else 1 if entry[0] >= 0.05 * frames else 2
               for cell, entry in voxels.items()}
    layer_reach = {}
    for cell, entry in voxels.items():
        if kind_of[cell] < 2:
            layer_reach[cell[2]] = max(layer_reach.get(cell[2], 0.0), entry[3])
    ground = {layer for layer, reach in layer_reach.items() if reach > 0.8 * REGION_RADIUS_M}
    rows = int(round(REGION_RADIUS_M / 0.1))
    table = np.zeros((rows, 4), int)
    inside = np.zeros(4, int)
    for cell, entry in voxels.items():
        kind = 3 if cell[2] in ground and kind_of[cell] == 1 else kind_of[cell]
        centre = (np.array(cell) + 0.5) * VOXEL_M
        table[min(int(np.hypot(centre[0], centre[1]) / 0.1), rows - 1), kind] += entry[1]
        inside[kind] += entry[2]
    print("  by recurrence, returns within 1 m of the axis and 0.6 m of base_link's height:")
    print("  radius m | the structure | what comes and goes | the ground at rest | the rest (the world's)")
    for row in range(rows):
        print(f"  {0.1 * row:.1f}-{0.1 * (row + 1):.1f} | {table[row, 0]} | {table[row, 1]} | {table[row, 3]} | {table[row, 2]}")
    print("  height m | the farthest return of the structure | of what comes and goes")
    layers = {}
    for cell, entry in voxels.items():
        if kind_of[cell] == 0 or (kind_of[cell] == 1 and cell[2] not in ground):
            reach = layers.setdefault(cell[2], [0.0, 0.0])
            reach[kind_of[cell]] = max(reach[kind_of[cell]], entry[3])
    for layer in sorted(layers, reverse=True):
        print(f"  {VOXEL_M * layer:+.2f} to {VOXEL_M * (layer + 1):+.2f} | {layers[layer][0]:.3f} | {layers[layer][1]:.3f}")
    recurring = [entry for cell, entry in voxels.items()
                 if kind_of[cell] == 0 or (kind_of[cell] == 1 and cell[2] not in ground)]
    if recurring:
        print(f"  the vehicle's own by recurrence: {sum(1 for cell in voxels if kind_of[cell] == 0)} voxels of the "
              f"structure; the farthest return {max(entry[3] for entry in recurring):.3f} m from the axis, heights "
              f"{min(entry[4] for entry in recurring):+.3f} to {max(entry[5] for entry in recurring):+.3f} m"
              + (f"; the ground at rest: the layer at {', '.join(f'{VOXEL_M * layer:+.2f}' for layer in sorted(ground))} m"
                 if ground else ""))
    else:
        print("  the vehicle's own by recurrence: no voxel returns in a twentieth of the clouds")
    print(f"  inside the filter's cylinder, a cloud: {inside[0] / max(frames, 1):.1f} of the structure, "
          f"{inside[1] / max(frames, 1):.1f} of what comes and goes, {inside[3] / max(frames, 1):.1f} of the ground "
          f"at rest, {inside[2] / max(frames, 1):.1f} of the rest; over the flight {inside[0]}, {inside[1]}, "
          f"{inside[3]}, {inside[2]}")
    if not poses:
        return
    print(f"  by the truth: {open_frames} clouds with nothing within {OPEN_REACH_M:.0f} m of the body")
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
        print(f"  own returns or noise: {len(radii)}, the largest radius {radii.max():.3f} m, heights "
              f"{heights.min():+.3f} to {heights.max():+.3f} m")
    else:
        print("  own returns: none")
    print(f"  the world's returns inside the filter's cylinder: {world_filtered.sum()} of {world.sum()} within "
          f"{NEAR_RADIUS_M} m of the axis")
    if ring_off.sum():
        shares = ", ".join(f"{'inside a truth voxel' if reach == 0.0 else f'within {reach:.2f} m'} "
                           f"{100.0 * count / ring_off.sum():.1f} percent" for reach, count in zip(ring_bands, ring_off))
        print(f"  the world's returns between the cylinder and 0.9 m, {ring_off.sum()}: {shares}")


if __name__ == "__main__":
    main()

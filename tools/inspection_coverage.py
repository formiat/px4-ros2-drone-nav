#!/usr/bin/env python3
"""inspection_coverage.py RUN_DIR [--grid=PATH] [--passes-grid=PATH] [--frames=CSV]

The inspection's measure (roadmap item 47, part 5's step (в2)), by the truth, as tools/survey_map_check.py is the
survey's. From RUN_DIR (log/runs/rN or a kept copy): ros_drone_nav.log or .log.gz (the survey node's
INSPECTION_STARTED, INSPECTION_PLAN, INSPECTION_FRAME and INSPECTION_DONE lines, the monitor's MISSION_LANDED),
gz_pose.csv (the true pose: t, x, y, z, qw, qx, qy, qz, wall clock) and manifest.json (the sensor set). The truth
grid is log/tools/truth25/urban_r025.occupancy3d unless --grid.

The object's surface by the truth: the truth's occupied voxels whose centres lie inside the command's box (as the
survey node takes the memory's) with a free face
neighbour, once for each side they are open to (the truth is the mesh's surface voxelized, a wall one voxel thick
open on both sides), each with its normal (the plane of the surface voxels within 0.6 m, toward that side), kept
where the body fits at the distance and sees the voxel from there: nothing of the truth within the body's 0.55 m
of the voxel's point d out along the normal, nor on the line between, and the point in the free space the flight
was in (the truth's free voxels joined to the frames' true positions within the measure's window: the truth
holds no world's outside, and the far side of a shell wall is free in it). A voxel is covered when one frame saw it: the camera, at the frame's true pose and its mount on the model,
within d plus or minus 0.5 m of it, its line within 45 degrees of the normal, the voxel in the camera's field, and
the line of sight free of the truth. The camera is the set's: the lidar's thermal camera (57 x 44 degrees, 0.12 m
ahead of the model's origin and 0.60 m above it), the stereo pair's left (120 x 105 degrees, 0.32 ahead, 0.10 left,
0.26 up).

The distance at a frame is to the truth in the ordered box (and a voxel round it, but for under its bottom): the
object's surface, not a floor the vehicle stands low over nor the one the object stands on. Printed: the coverage, whole, by face (each voxel under the side its normal looks to: -x, +x, -y, +y, the top, the
bottom), over the sides together and, for the sides' uncovered voxels, by height over the box's foot; the true
distance from the vehicle (base_link, 0.24 m above the model's origin) to the
nearest truth voxel at each frame, p50 and p95 of its difference from d and its least; over the whole passes (every
true pose from the first INSPECTION_PLAN to INSPECTION_DONE, by the log's wall clock and the pose's) the least
horizontal distance from base_link to the truth at the envelope's height (0.23 m under it to 0.35 m over it: the
clearance law's own terms, 0.82 m), to the voxel's face and to its centre, with the seconds within the law of a
face. Both distances are to the voxel's box, the lower bound of a surface voxelized at the grid's step, and are read
on the truth grid or, by --passes-grid, on a finer voxelization of the same world: the 0.25 m grid puts the hall's
wall 0.13 to 0.19 m nearer than it stands (the lidar set's frames read 0.10 to 0.17 m under d on it at the median
and 0.02 to 0.04 m over d at 0.0625 m) and cannot tell 0.70 m from 0.95 against the law. The finer grid:
voxelize_sdf_collisions --sdf external/environment-candidates/work/urban_practice_01_collisions.sdf --resolution-m
0.0625 --margin-m 2 --maximum-voxel-count 12000000000. Then the frames' true heading error from facing the voxel
they look at; the passes' time on the
simulation clock (the first frame's approach to the last frame) and its share at rest (true speed under 0.3 m/s);
whether the mission landed and disarmed. --frames writes each frame's row."""
from __future__ import annotations

import bisect
import csv
import gzip
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from inspection_plane import dense_truth, options  # noqa: E402
from validate_static_cooperative_scenario import Occupancy3D  # noqa: E402

BASE_LINK_M = 0.24
BODY_RADIUS_M = 0.55
CLEARANCE_M = 0.82
# The envelope's height about base_link (physical_footprint_*_extent_m, K97).
ENVELOPE_DOWN_M = 0.23
ENVELOPE_UP_M = 0.35
RANGE_TOLERANCE_M = 0.5
FACING_DEG = 45.0
FIT_RADIUS_M = 0.6
REST_SPEED_MPS = 0.3
# The set's camera: mount (forward, left, up) from the model's origin, horizontal field, width over height.
CAMERAS = {
    "lidar": ((0.12, 0.0, 0.60), 0.9948376736367679, 160 / 120),
    "stereo_tof": ((0.32, 0.10, 0.26), 2.0943951023931953, 1280 / 960),
}
NUMBER = r"([-+0-9.eE]+)"
TRIPLE = rf"\({NUMBER},{NUMBER},{NUMBER}\)"
STARTED = re.compile(rf"INSPECTION_STARTED box={TRIPLE}\.\.{TRIPLE} distance_m={NUMBER}")
FRAME = re.compile(rf"INSPECTION_FRAME index=(\d+) stamp_ns=(\d+) position={TRIPLE} [^\n]*?"
                   rf"heading_error_deg={NUMBER} distance_m={NUMBER}")
PASSES = re.compile(r"\[(\d+\.\d+)\] \[survey_mission_node\]: INSPECTION_(PLAN|DONE) ")
# The whole passes' least distance is looked for this far from the vehicle.
NEAR_M = 1.0
# A frame's distance is looked for this far from the vehicle.
FRAME_REACH_M = 3.0


def read_log(run: Path) -> str:
    plain = run / "ros_drone_nav.log"
    if plain.is_file():
        return plain.read_text(errors="replace")
    return gzip.open(run / "ros_drone_nav.log.gz", "rt", errors="replace").read()


def rotate(q, v):
    w, x, y, z = q
    u = np.array([x, y, z])
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


def main() -> int:
    positional, named = options(sys.argv[1:])
    if len(positional) != 1:
        print(__doc__, file=sys.stderr)
        return 2
    run = Path(positional[0])
    log = read_log(run)
    started = STARTED.search(log)
    if started is None:
        print(f"{run}: no INSPECTION_STARTED", file=sys.stderr)
        return 1
    values = [float(v) for v in started.groups()]
    box_low, box_high, d_m = np.array(values[0:3]), np.array(values[3:6]), values[6]
    manifest = json.loads((run / "manifest.json").read_text())
    sensors = manifest.get("effective_overrides", {}).get("NAVIGATION_SENSOR_PROFILE", "lidar")
    mount, hfov, aspect = CAMERAS["lidar" if sensors == "lidar" else "stereo_tof"]
    vfov = 2.0 * math.atan(math.tan(0.5 * hfov) / aspect)
    truth = sorted([float(v) for v in row] for row in csv.reader(open(run / "gz_pose.csv")) if len(row) >= 9)
    stamps = [row[0] for row in truth]

    def pose_at(sim_s: float):
        row = truth[min(bisect.bisect_left(stamps, sim_s), len(truth) - 1)]
        return np.array(row[1:4]), row[4:8]

    grid = Occupancy3D.load(Path(named.get("grid", "log/tools/truth25/urban_r025.occupancy3d")))
    b = grid.bounds
    res = b.resolution_m
    origin = np.array([b.origin_x_m, b.origin_y_m, b.origin_z_m])
    margin = d_m + RANGE_TOLERANCE_M + 2.0
    low = np.floor((box_low - margin - origin) / res).astype(int)
    high = np.ceil((box_high + margin - origin) / res).astype(int)
    dense = dense_truth(grid, low, high)

    def centre(index):
        return origin + (np.asarray(index) + low + 0.5) * res

    def occupied(point) -> bool:
        index = np.floor((np.asarray(point) - origin) / res).astype(int) - low
        return bool(np.all(index >= 0) and np.all(index < dense.shape) and dense[tuple(index)])

    faces = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]])
    in_box_low = np.ceil((box_low - origin) / res - 0.5).astype(int) - low
    in_box_high = np.floor((box_high - origin) / res - 0.5).astype(int) - low
    surface, open_sides = [], []
    for index in np.argwhere(dense):
        if np.any(index < in_box_low) or np.any(index > in_box_high):
            continue
        for face in faces:
            neighbour = index + face
            if np.all(neighbour >= 0) and np.all(neighbour < dense.shape) and not dense[tuple(neighbour)]:
                surface.append(index)
                open_sides.append(face.astype(float))
    surface = np.array(surface)
    reach = int(math.ceil(FIT_RADIUS_M / res))
    body = int(math.ceil(BODY_RADIUS_M / res))
    body_offsets = np.array([(i, j, k) for i in range(-body, body + 1) for j in range(-body, body + 1)
                             for k in range(-body, body + 1) if math.dist((i, j, k), (0, 0, 0)) * res <= BODY_RADIUS_M])
    surface_set = {tuple(index) for index in surface}
    frames = [(int(m.group(1)), int(m.group(2)) * 1.0e-9, float(m.group(6)), float(m.group(7)))
              for m in FRAME.finditer(log)]
    # The free space the flight was in: flooded from the frames' true positions.
    flown = np.zeros(dense.shape, dtype=bool)
    queue = []
    for _, sim_s, _, _ in frames:
        position, _ = pose_at(sim_s)
        start = np.floor((position + np.array([0.0, 0.0, BASE_LINK_M]) - origin) / res).astype(int) - low
        if np.all(start >= 0) and np.all(start < dense.shape) and not dense[tuple(start)] \
                and not flown[tuple(start)]:
            flown[tuple(start)] = True
            queue.append(start)
    while queue:
        cell = queue.pop()
        for face in faces:
            neighbour = cell + face
            if (np.all(neighbour >= 0) and np.all(neighbour < dense.shape) and not dense[tuple(neighbour)]
                    and not flown[tuple(neighbour)]):
                flown[tuple(neighbour)] = True
                queue.append(neighbour)
    cells, normals, unreachable, taken = [], [], 0, set()
    for index, side in zip(surface, open_sides):
        members = [centre(index + (i, j, k)) for i in range(-reach, reach + 1) for j in range(-reach, reach + 1)
                   for k in range(-reach, reach + 1) if tuple(index + (i, j, k)) in surface_set
                   and math.dist((i, j, k), (0, 0, 0)) * res <= FIT_RADIUS_M]
        normal = side / np.linalg.norm(side)
        if len(members) >= 6:
            points = np.array(members)
            _, vectors = np.linalg.eigh(np.cov((points - points.mean(0)).T))
            normal = vectors[:, 0] * (1.0 if np.dot(vectors[:, 0], side) >= 0.0 else -1.0)
        # A voxel open on two sides of one plane counts once a side.
        key = (tuple(index), tuple(np.round(normal, 1)))
        if key in taken:
            continue
        taken.add(key)
        point = centre(index) + d_m * normal
        at = np.floor((point - origin) / res).astype(int) - low
        around = at + body_offsets
        steps = int((d_m - 2.0 * res) / 0.1)
        if (np.any(around < 0) or np.any(around >= dense.shape) or dense[tuple(around.T)].any()
                or not flown[tuple(at)]
                or any(occupied(point - normal * (s * 0.1)) for s in range(0, steps + 1))):
            unreachable += 1
            continue
        cells.append(centre(index))
        normals.append(normal)
    cells, normals = np.array(cells), np.array(normals)

    covered = np.zeros(len(cells), dtype=bool)
    rows = []
    tan_h, tan_v = math.tan(0.5 * hfov), math.tan(0.5 * vfov)
    facing = math.cos(math.radians(FACING_DEG))
    # The distances are read on the passes' grid: the truth's, or a finer voxelization of the same world.
    fine = Occupancy3D.load(Path(named["passes-grid"])) if "passes-grid" in named else grid
    step = fine.bounds.resolution_m
    corner = np.array([fine.bounds.origin_x_m, fine.bounds.origin_y_m, fine.bounds.origin_z_m])
    if frames:
        stood = np.array([pose_at(sim_s)[0] for _, sim_s, _, _ in frames])
        frames_low = np.floor((stood.min(0) - FRAME_REACH_M - corner) / step).astype(int)
        frames_high = np.ceil((stood.max(0) + FRAME_REACH_M - corner) / step).astype(int)
        about = corner + (np.argwhere(dense_truth(fine, frames_low, frames_high)) + frames_low + 0.5) * step
        # The surface is the object's: the truth in the ordered box and a voxel round it, not the floor under a
        # frame taken low over it (r5599), nor the floor the object stands on: nothing under the box's bottom
        # (ordered half a metre wider than the object, the box took in a strip of floor at the object's foot,
        # which a frame low at the face read 1.1 to 1.35 m off with the face 1.5 to 1.9 m away: r5703).
        about = about[np.all((about >= box_low - np.array([res, res, 0.0])) & (about <= box_high + res), axis=1)]
    for index, sim_s, logged_heading, logged_distance in frames:
        position, q = pose_at(sim_s)
        camera = position + rotate(q, np.array(mount))
        forward, left, up = (rotate(q, np.array(axis, dtype=float)) for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1)))
        seen = 0
        for k, (cell, normal) in enumerate(zip(cells, normals)):
            line = cell - camera
            distance = float(np.linalg.norm(line))
            ahead = float(np.dot(line, forward))
            if (abs(distance - d_m) > RANGE_TOLERANCE_M or ahead <= 0.0
                    or -np.dot(line, normal) < facing * distance
                    or abs(np.dot(line, left)) > tan_h * ahead or abs(np.dot(line, up)) > tan_v * ahead):
                continue
            steps = int((distance - 2.0 * res) / 0.1)
            if any(occupied(camera + line * (s * 0.1 / distance)) for s in range(1, steps + 1)):
                continue
            seen += 1
            covered[k] = True
        base = position + np.array([0.0, 0.0, BASE_LINK_M])
        nearest = float(np.min(np.linalg.norm(np.maximum(np.abs(about - base) - 0.5 * step, 0.0), axis=1)))
        heading = math.nan
        if len(cells):
            looked = int(np.argmin(np.linalg.norm(cells - (camera + d_m * forward), axis=1)))
            heading = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(forward, -normals[looked]))))))
        rows.append((index, sim_s, nearest, heading, seen, logged_distance, logged_heading))

    print(f"{run.name}: the box {box_low.tolist()}..{box_high.tolist()}, d {d_m:.2f} m, the {sensors} set's camera "
          f"({math.degrees(hfov):.0f} x {math.degrees(vfov):.0f} degrees)")
    # The passes are planned again after each viewpoint: the first plan, the last and their count.
    plans = re.findall(r"INSPECTION_PLAN [^\n]*", log)
    done = re.search(r"INSPECTION_DONE [^\n]*", log)
    print(f"  {len(plans)} plans; the first: {plans[0] if plans else 'none'}")
    if len(plans) > 1:
        print(f"  the last: {plans[-1]}")
    print(f"  {done.group(0) if done else 'no INSPECTION_DONE'}")
    print(f"  the truth's surface in the box: {len(cells)} voxels the body reaches at d "
          f"({unreachable} more it does not)")
    share = float(covered.mean()) if len(cells) else 0.0
    print(f"  coverage: {int(covered.sum())} of {len(cells)} = {share:.3f} ({len(frames)} frames)")
    # By face: each voxel under the side its normal looks to (a normal steeper than 45 degrees is the top's or
    # the bottom's), the sides together, and how many of the sides' uncovered voxels stand in each quarter metre
    # over the box's foot.
    if len(cells):
        steep = np.abs(normals[:, 2]) >= math.sqrt(0.5)
        along_x = np.abs(normals[:, 0]) >= np.abs(normals[:, 1])
        names = np.where(steep, np.where(normals[:, 2] > 0.0, "top", "bottom"),
                         np.where(along_x, np.where(normals[:, 0] > 0.0, "+x", "-x"),
                                  np.where(normals[:, 1] > 0.0, "+y", "-y")))
        parts = []
        for name in ("-x", "+x", "-y", "+y", "top", "bottom"):
            of = names == name
            if of.any():
                parts.append(f"{name} {int(covered[of].sum())} of {int(of.sum())} = {covered[of].mean():.3f}")
        print("  by face: " + "; ".join(parts))
        sides = ~steep
        if sides.any():
            print(f"  the sides together: {int(covered[sides].sum())} of {int(sides.sum())} = "
                  f"{covered[sides].mean():.3f}")
            heights = np.round(cells[sides][:, 2] - box_low[2], 3)
            missed = ~covered[sides]
            print("  the sides' uncovered voxels by height over the box's foot, m: "
                  + ", ".join(f"{height:.2f}: {int(missed[heights == height].sum())} of "
                              f"{int((heights == height).sum())}" for height in sorted(set(heights))))
    if rows:
        errors = sorted(abs(r[2] - d_m) for r in rows)
        headings = sorted(r[3] for r in rows)

        def at(values, q):
            return values[min(len(values) - 1, int(round(q * (len(values) - 1))))]
        least = min(r[2] for r in rows)
        print(f"  the true distance's error from d: p50 {at(errors, 0.5):.2f} m, p95 {at(errors, 0.95):.2f} m; "
              f"the least distance {least:.2f} m ({'outside' if least >= CLEARANCE_M else 'INSIDE'} the "
              f"clearance law {CLEARANCE_M} m)")
        print(f"  the true heading's error from facing the surface: p50 {at(headings, 0.5):.1f}, "
              f"p95 {at(headings, 0.95):.1f} degrees")
        first, last = rows[0][1], rows[-1][1]
        a, z = bisect.bisect_left(stamps, first), bisect.bisect_right(stamps, last)
        resting = 0.0
        for i in range(a, z - 1):
            dt = truth[i + 1][0] - truth[i][0]
            if dt > 0 and math.dist(truth[i][1:4], truth[i + 1][1:4]) / dt < REST_SPEED_MPS:
                resting += dt
        print(f"  the passes, first frame to last: {last - first:.1f} s, at rest {resting:.1f} s")
    # The whole passes: every true pose from the first plan to INSPECTION_DONE against the truth about it, in the
    # clearance law's own terms (the envelope's height about base_link, the distance horizontal).
    marks = [float(m.group(1)) for m in PASSES.finditer(log)]
    walls = [row[8] for row in truth]
    passes = truth[bisect.bisect_left(walls, marks[0]):bisect.bisect_right(walls, marks[-1])] if marks else []
    if passes:
        bases = np.array([row[1:4] for row in passes]) + np.array([0.0, 0.0, BASE_LINK_M])
        near_low = np.floor((bases.min(0) - NEAR_M - step - corner) / step).astype(int)
        near_high = np.ceil((bases.max(0) + NEAR_M + step - corner) / step).astype(int)
        near = dense_truth(fine, near_low, near_high)
        span = int(math.ceil(NEAR_M / step)) + 1
        offsets = np.array([(i, j, k) for i in range(-span, span + 1) for j in range(-span, span + 1)
                            for k in range(-int(math.ceil(ENVELOPE_DOWN_M / step)) - 1,
                                           int(math.ceil(ENVELOPE_UP_M / step)) + 2)])
        least_m, least_centre_m, least_row, inside_s = math.inf, math.inf, None, 0.0
        for n, (row, base) in enumerate(zip(passes, bases)):
            around = np.floor((base - corner) / step).astype(int) + offsets
            taken_cells = around[near[tuple((around - near_low).T)]]
            centres = corner + (taken_cells + 0.5) * step - base
            centres = centres[(centres[:, 2] + 0.5 * step > -ENVELOPE_DOWN_M)
                              & (centres[:, 2] - 0.5 * step < ENVELOPE_UP_M)]
            if not len(centres):
                continue
            faces_m = np.hypot(*np.maximum(np.abs(centres[:, :2]) - 0.5 * step, 0.0).T)
            k = int(np.argmin(faces_m))
            if faces_m[k] < CLEARANCE_M and n + 1 < len(passes):
                inside_s += passes[n + 1][0] - row[0]
            if faces_m[k] < least_m:
                least_m, least_centre_m, least_row = float(faces_m[k]), float(np.hypot(*centres[k, :2])), row
        if least_row is None:
            print(f"  the whole passes ({passes[-1][0] - passes[0][0]:.1f} s): nothing of the truth ({step} m) within "
                  f"{NEAR_M} m at the envelope's height")
        else:
            print(f"  the whole passes ({passes[-1][0] - passes[0][0]:.1f} s), the truth ({step} m) at the envelope's "
                  f"height ({ENVELOPE_DOWN_M} m under base_link to {ENVELOPE_UP_M} m over it): the least horizontal "
                  f"distance {least_m:.2f} m to a voxel's face, {least_centre_m:.2f} m to its centre, at "
                  f"{least_row[0]:.1f} s, ({least_row[1]:.2f}, {least_row[2]:.2f}, {least_row[3] + BASE_LINK_M:.2f}); "
                  f"{inside_s:.1f} s within the clearance law's {CLEARANCE_M} m of a voxel's face")
    landed = re.search(r"MISSION_LANDED disarmed=true", log) is not None
    print(f"  landed and disarmed: {'yes' if landed else 'NO'}")
    if "frames" in named:
        with open(named["frames"], "w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(["index", "sim_s", "true_distance_m", "true_heading_error_deg", "voxels_seen",
                             "logged_distance_m", "logged_heading_error_deg"])
            writer.writerows(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main())

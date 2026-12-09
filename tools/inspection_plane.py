#!/usr/bin/env python3
"""inspection_plane.py queries GZ_POSE.csv QUERIES.csv [--grid=PATH] [--every=S] [--per=N] [--d=M]
inspection_plane.py field RUN_DIR QUERIES.csv FIELD.csv [--d=M]
inspection_plane.py summary PLANES.csv FIELD.csv [--label=NAME] [--d=M]

Roadmap item 64's third use measured before it is built: the wall's plane and distance an inspection pass would
take, from the estimators' cell planes (point_plane_map_3d) against the gradient of the obstacle memory's distance
field, both against the truth.

`queries`: the true walls near the vehicle. Every S seconds (default 2) of the flight after the climb, the truth
grid's wall voxels (log/tools/truth25/urban_r025.occupancy3d unless --grid; an occupied voxel with a free face
neighbour whose plane, fitted to the surface voxels within 0.6 m, is planar and within 17 degrees of vertical)
within 3 m of the true base_link; at most N of them a moment (default 40, drawn with a fixed seed). Each is kept
only where its inspection point, d metres (default 1.5) out along the wall's normal, is free in the truth with no
truth nearer than d - 0.25 m: the wall is what the pass would face. QUERIES.csv: t_ns, the surface point (the
centroid of the fitted voxels), the normal (out of the wall). The planes answer them through
drone_city_nav/tools/plane_normals.cpp (PLANES.csv).

`field`: the memory's own answer, from the raw snapshots the flight recorded (RUN_DIR/raw_snapshot_3d_revision_*.json,
RAW_SNAPSHOT_BOUNDS_M; one about every 30 s), each query read in the latest snapshot stamped before it: whether an
occupied cell lies within 0.6 m of the surface point, and at the inspection point the distance to the nearest
occupied cell's centre and its central-difference gradient at the lattice's step (the planner's probe). The
snapshots are in the map frame, the estimate's: its error (0.02 to 0.10 m at a patrol lap's end) is in the field's
numbers as it is in flight.

`summary`: the share of the queries with a cell plane (the map's nearest point within 0.6 m of the surface point,
its cell planar) and with the field (an occupied cell within 0.6 m); the normal's error in degrees (the plane's
unsigned, the field's gradient signed: it must point out of the wall) and the distance's error at the inspection
point (plane: the distance to the cell's plane; field: the distance to the nearest occupied cell's centre, half a
cell, 0.125 m, short of its face), p50 and p95 each. The truth is the 0.25 m voxelization: its own plane sits up to
0.125 m off the mesh, so a distance error under that is not resolved."""
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from validate_static_cooperative_scenario import CHUNK_SIZE, Occupancy3D  # noqa: E402

BASE_LINK_M = 0.24
NEAR_M = 3.0
FIT_RADIUS_M = 0.6
WALL_TILT_DEG = 17.0
PLANAR_RATIO = 0.1


def options(arguments):
    named = {}
    positional = []
    for argument in arguments:
        if argument.startswith("--"):
            key, _, value = argument[2:].partition("=")
            named[key] = value
        else:
            positional.append(argument)
    return positional, named


def dense_truth(grid: Occupancy3D, low, high):
    """The truth's occupancy in the voxel box [low, high), as a dense array."""
    shape = tuple(int(h - l) for l, h in zip(low, high))
    dense = np.zeros(shape, dtype=bool)
    for (ci, cj, ck), words in grid.chunks.items():
        base = np.array([ci, cj, ck]) * CHUNK_SIZE
        if np.any(base + CHUNK_SIZE <= low) or np.any(base >= high):
            continue
        bits = np.unpackbits(np.array(words, dtype="<u8").view(np.uint8), bitorder="little")[: CHUNK_SIZE ** 3]
        block = bits.reshape(CHUNK_SIZE, CHUNK_SIZE, CHUNK_SIZE).transpose(2, 1, 0).astype(bool)
        lo = np.maximum(base, low)
        hi = np.minimum(base + CHUNK_SIZE, high)
        dense[tuple(slice(a - l, b - l) for a, b, l in zip(lo, hi, low))] = \
            block[tuple(slice(a - c, b - c) for a, b, c in zip(lo, hi, base))]
    return dense


def queries(arguments, named):
    pose_path, out_path = Path(arguments[0]), Path(arguments[1])
    grid = Occupancy3D.load(Path(named.get("grid", "log/tools/truth25/urban_r025.occupancy3d")))
    every_s = float(named.get("every", "2"))
    per = int(named.get("per", "40"))
    d_m = float(named.get("d", "1.5"))
    b = grid.bounds
    res = b.resolution_m
    origin = np.array([b.origin_x_m, b.origin_y_m, b.origin_z_m])
    rows = np.array([[float(v) for v in row[:8]] for row in csv.reader(open(pose_path)) if row and row[0][0].isdigit()])
    t, position, q = rows[:, 0], rows[:, 1:4], rows[:, 4:8]
    w, x, y, z = q.T
    up = np.stack([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)], 1)
    base_link = position + BASE_LINK_M * up
    climbed = np.flatnonzero(base_link[:, 2] > base_link[0, 2] + 1.0)
    if len(climbed) == 0:
        sys.exit(f"{pose_path}: no climb")
    moments = []
    next_t = t[climbed[0]]
    for index in range(climbed[0], climbed[-1] + 1):
        if t[index] >= next_t:
            moments.append(index)
            next_t = t[index] + every_s
    reach = NEAR_M + d_m + 1.0
    low = np.floor((base_link[moments].min(0) - reach - origin) / res).astype(int)
    high = np.floor((base_link[moments].max(0) + reach - origin) / res).astype(int) + 1
    low = np.maximum(low, 0)
    high = np.minimum(high, [b.width, b.height, b.depth])
    dense = dense_truth(grid, low, high)
    print(f"start: {len(moments)} moments, truth box {dense.shape} voxels, {int(dense.sum())} occupied",
          file=sys.stderr, flush=True)
    padded = np.pad(dense, 1)
    free_face = np.zeros_like(dense)
    for axis in range(3):
        for step in (-1, 1):
            free_face |= ~np.roll(padded, step, axis)[1:-1, 1:-1, 1:-1]
    surface = dense & free_face
    fit_cells = int(math.ceil(FIT_RADIUS_M / res))
    offsets = np.array([(i, j, k) for i in range(-fit_cells, fit_cells + 1) for j in range(-fit_cells, fit_cells + 1)
                        for k in range(-fit_cells, fit_cells + 1) if (i * i + j * j + k * k) * res * res <= FIT_RADIUS_M ** 2])
    clear_cells = int(math.ceil((d_m - res) / res))
    clear_offsets = np.array([(i, j, k) for i in range(-clear_cells, clear_cells + 1)
                              for j in range(-clear_cells, clear_cells + 1) for k in range(-clear_cells, clear_cells + 1)
                              if (i * i + j * j + k * k) * res * res < (d_m - res) ** 2])
    surface_index = np.argwhere(surface)
    surface_centres = origin + (surface_index + low + 0.5) * res
    from scipy.spatial import cKDTree
    tree = cKDTree(surface_centres)
    rng = np.random.default_rng(64)
    fitted = {}
    written = 0
    kept_walls = 0
    with open(out_path, "w") as out:
        for done, index in enumerate(moments):
            near = tree.query_ball_point(base_link[index], NEAR_M)
            walls = []
            for s in near:
                if s not in fitted:
                    fitted[s] = fit(surface_index[s], offsets, surface, dense, origin, low, res, d_m, clear_offsets)
                if fitted[s] is not None:
                    walls.append(s)
            kept_walls += len(walls)
            chosen = walls if len(walls) <= per else list(rng.choice(walls, per, replace=False))
            stamp_ns = int(round(t[index] * 1e9))
            for s in chosen:
                centroid, normal = fitted[s]
                out.write("%d,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f\n" % (stamp_ns, *centroid, *normal))
                written += 1
            if (done + 1) % 100 == 0:
                print(f"  done {done + 1} of {len(moments)} moments, {written} queries", file=sys.stderr, flush=True)
    print(f"end: {written} queries; wall voxels within {NEAR_M:.0f} m a moment: {kept_walls / len(moments):.1f}",
          file=sys.stderr)


def fit(cell, offsets, surface, dense, origin, low, res, d_m, clear_offsets):
    """A wall voxel's plane: the surface voxels within the fit radius, planar, near vertical, facing free space
    whose inspection point is clear; None otherwise."""
    shape = np.array(surface.shape)
    neighbours = cell + offsets
    inside = np.all((neighbours >= 0) & (neighbours < shape), 1)
    neighbours = neighbours[inside]
    members = neighbours[surface[tuple(neighbours.T)]]
    if len(members) < 6:
        return None
    centres = origin + (members + low + 0.5) * res
    centroid = centres.mean(0)
    values, vectors = np.linalg.eigh(np.cov((centres - centroid).T))
    if values[0] > PLANAR_RATIO * values[1]:
        return None
    normal = vectors[:, 0]
    occupied = neighbours[dense[tuple(neighbours.T)]]
    mass = origin + (occupied + low + 0.5) * res
    if np.dot(mass.mean(0) - centroid, normal) > 0.0:
        normal = -normal
    if abs(normal[2]) > math.sin(math.radians(WALL_TILT_DEG)):
        return None
    point = centroid + d_m * normal
    at = np.floor((point - origin) / res).astype(int) - low
    around = at + clear_offsets
    if np.any(around < 0) or np.any(around >= shape):
        return None
    if dense[tuple(around.T)].any():
        return None
    return centroid, normal


def field(arguments, named):
    import json
    from scipy.spatial import cKDTree
    run, queries_path, out_path = Path(arguments[0]), Path(arguments[1]), Path(arguments[2])
    d_m = float(named.get("d", "1.5"))
    rows = [[float(v) for v in row] for row in csv.reader(open(queries_path)) if row]
    snapshots = []
    for path in run.glob("raw_snapshot_3d_revision_*.json"):
        header = json.loads(path.read_text())["header"]["stamp"]
        snapshots.append((header["sec"] * 1_000_000_000 + header["nanosec"], path))
    snapshots.sort()
    stamps = [stamp for stamp, _ in snapshots]
    print(f"start: {len(rows)} queries, {len(snapshots)} snapshots", file=sys.stderr, flush=True)
    answered = 0
    with open(out_path, "w") as out:
        out.write("t_ns,x,y,z,tx,ty,tz,field_found,field_m,gx,gy,gz,cells_found,cx,cy,cz,mx,my,mz\n")
        for index, (stamp, path) in enumerate(snapshots):
            end = stamps[index + 1] if index + 1 < len(stamps) else math.inf
            mine = [r for r in rows if stamp <= r[0] < end]
            if not mine:
                continue
            document = json.loads(path.read_text())
            grid = document["grid"]
            res = float(grid["resolution_m"])
            origin = np.array(grid["origin_m"], dtype=float)
            chunk = int(grid["chunk_size_cells"])
            centres = []
            for entry in document["chunks"]:
                words = np.array([int(w, 16) for w in entry["occupied_words_hex"]], dtype="<u8")
                bits = np.unpackbits(words.view(np.uint8), bitorder="little")[: chunk ** 3]
                cells = np.argwhere(bits.reshape(chunk, chunk, chunk).transpose(2, 1, 0))
                if len(cells):
                    centres.append(origin + (np.array(entry["index"]) * chunk + cells + 0.5) * res)
            occupied = np.concatenate(centres)
            tree = cKDTree(occupied)
            for r in mine:
                surface, normal = np.array(r[1:4]), np.array(r[4:7])
                point = surface + d_m * normal
                found = tree.query(surface)[0] <= 0.6
                distance = tree.query(point)[0]
                gradient = [tree.query(point + res * axis)[0] - tree.query(point - res * axis)[0] for axis in np.eye(3)]
                # The memory's own plane: its occupied cells within the fit radius of the nearest one, as the truth's.
                cells = occupied[tree.query_ball_point(occupied[tree.query(surface)[1]], FIT_RADIUS_M)]
                centroid, plane = np.zeros(3), np.zeros(3)
                planar = False
                if found and len(cells) >= 6:
                    centroid = cells.mean(0)
                    values, vectors = np.linalg.eigh(np.cov((cells - centroid).T))
                    planar = values[0] <= PLANAR_RATIO * values[1]
                    plane = vectors[:, 0]
                out.write("%d,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f,%d,%.4f,%.4f,%.4f,%.4f,%d,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f\n"
                          % (int(r[0]), *surface, *normal, int(found), distance, *gradient, int(planar), *centroid,
                             *plane))
                answered += 1
            print(f"  done {index + 1} of {len(snapshots)} snapshots, {answered} queries answered", file=sys.stderr,
                  flush=True)
    print(f"end: {answered} of {len(rows)} queries answered (those before the first snapshot are not)",
          file=sys.stderr)


def percentiles(values):
    if len(values) == 0:
        return "-"
    p50, p95 = np.percentile(values, [50, 95])
    return f"{p50:.2f} / {p95:.2f}"


def read_rows(path):
    with open(path) as source:
        return [{key: float(value) for key, value in row.items()} for row in csv.DictReader(source)]


def summary(arguments, named):
    label = named.get("label", "")
    d_m = float(named.get("d", "1.5"))
    planes = read_rows(arguments[0])
    fields = read_rows(arguments[1])
    by_query = {(r["t_ns"], r["x"], r["y"], r["z"]): r for r in fields}
    rows = [(p, by_query[(p["t_ns"], p["x"], p["y"], p["z"])]) for p in planes
            if (p["t_ns"], p["x"], p["y"], p["z"]) in by_query]
    if not rows:
        sys.exit("no query answered by both")
    total = len(rows)

    def plane_errors(r):
        n_t = np.array([r["tx"], r["ty"], r["tz"]])
        n_c = np.array([r["nx"], r["ny"], r["nz"]])
        s = np.array([r["x"], r["y"], r["z"]])
        p = np.array([r["px"], r["py"], r["pz"]])
        angle = math.degrees(math.acos(min(1.0, abs(float(np.dot(n_c, n_t))))))
        return angle, abs(float(np.dot(n_c, s + d_m * n_t - p))) - d_m

    def field_errors(r):
        n_t = np.array([r["tx"], r["ty"], r["tz"]])
        g = np.array([r["gx"], r["gy"], r["gz"]])
        length = float(np.linalg.norm(g))
        angle = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(g, n_t)) / length)))) if length > 0 else 180.0
        return angle, r["field_m"] - d_m

    def memory_plane_errors(r):
        n_t = np.array([r["tx"], r["ty"], r["tz"]])
        n_m = np.array([r["mx"], r["my"], r["mz"]])
        s = np.array([r["x"], r["y"], r["z"]])
        c = np.array([r["cx"], r["cy"], r["cz"]])
        angle = math.degrees(math.acos(min(1.0, abs(float(np.dot(n_m, n_t))))))
        return angle, abs(float(np.dot(n_m, s + d_m * n_t - c))) - d_m

    pe = np.array([plane_errors(p) for p, _ in rows if p["found"] > 0]).reshape(-1, 2)
    fe = np.array([field_errors(f) for _, f in rows if f["field_found"] > 0]).reshape(-1, 2)
    me = np.array([memory_plane_errors(f) for _, f in rows if f["cells_found"] > 0]).reshape(-1, 2)
    print(f"{label}: {total} wall queries; with a cell plane {len(pe) / total:.3f}, with the field "
          f"{len(fe) / total:.3f}, with a plane of the memory's cells {len(me) / total:.3f}")
    for name, e in (("cell plane", pe), ("field", fe), ("memory plane", me)):
        print(f"  {name:12s}: normal error deg p50/p95 {percentiles(e[:, 0])}; distance error m p50/p95 "
              f"{percentiles(e[:, 1])} (abs {percentiles(np.abs(e[:, 1]))})")


if __name__ == "__main__":
    positional, named = options(sys.argv[1:])
    if not positional or positional[0] not in ("queries", "field", "summary"):
        sys.exit(__doc__)
    {"queries": queries, "field": field, "summary": summary}[positional[0]](positional[1:], named)

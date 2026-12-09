#!/usr/bin/env python3
"""landing_patch.py RUN...: how even the ground was where each flight's vehicle came to rest, and whether its
memory knew a level patch near it (roadmap item 64, the second use: a place to land). One line a run of
log/runs/RUN (or a directory holding a run's records):

- the world (the manifest's) and how the flight ended: its last rest on the ground after a descent, by the truth
  (gz_pose.csv: the vertical speed under 0.05 m/s for half a second after the last descent faster than 0.15 m/s);
- the touchdown's speed (the fastest descent in the half second before the rest) and the vehicle's resting tilt
  two seconds after it (the body's up axis against the world's): the slope and the step under its skids show as
  that tilt; uneven when it is 21 degrees or more (x500: the skids 0.264 m apart, 0.209 m of leg under the body,
  half of it across the skids is 20.7 degrees, which is also the airframe's tip angle with the lidar, K105); a
  contact the stack reported (a VEHICLE_DESTROYED line: a crash, or a landing the stack did not declare, A9) is
  named beside it;
- what the memory knew there (the flight's last raw snapshot, the obstacle memory's voxels of 0.25 m, round the
  last position the planner held, mppi/mppi_track.jsonl): the spread of the floor's height under the vehicle (the
  top occupied voxel under it in each column within 0.35 m) and whether a level patch of the vehicle's size (3 x 3
  columns, 0.75 m, their top occupied voxels at one height, every column occupied) lies within 2.0 m (the 4 s of
  rung 1's hold at the descent's 0.5 m/s).

The runs are read on all cores but two; the start, the total and the count done go to stderr. Host.

  python3 tools/landing_patch.py r5016 r5005
"""
from __future__ import annotations

import csv
import json
import math
import multiprocessing
import os
import sys
import time
from pathlib import Path

import numpy as np

TIP_DEG = 21.0
REACH_M = 2.0
FOOTPRINT_M = 0.35


def resolve(run: str) -> Path:
    path = Path(run)
    return path if path.is_dir() else Path("log/runs") / run


def world_of(directory: Path) -> str:
    try:
        text = json.loads((directory / "manifest.json").read_text()).get("world", {}).get("path", "")
    except (OSError, ValueError):
        return "?"
    for name in ("urban", "cave", "finals", "open_sky"):
        if name in text:
            return name
    return "?"


def floor_heights(snapshot: Path, centre: np.ndarray):
    """The top occupied voxel under the centre in each column within REACH_M + one patch: (i, j) -> z, in metres."""
    data = json.loads(snapshot.read_text())
    grid = data["grid"]
    size, resolution = grid["chunk_size_cells"], grid["resolution_m"]
    origin = np.array([grid["origin_m"]["x"], grid["origin_m"]["y"], grid["origin_m"]["z"]]) if isinstance(
        grid["origin_m"], dict) else np.array(grid["origin_m"])
    columns: dict[tuple[int, int], float] = {}
    reach = REACH_M + 1.0
    for chunk in data["chunks"]:
        cx, cy, cz = chunk["index"]
        words = np.array([int(word, 16) for word in chunk["occupied_words_hex"]], dtype=np.uint64)
        bits = np.unpackbits(words.view(np.uint8), bitorder="little").reshape(size, size, size).transpose(2, 1, 0)
        for i, j, k in zip(*np.nonzero(bits)):
            x = origin[0] + (cx * size + i + 0.5) * resolution
            y = origin[1] + (cy * size + j + 0.5) * resolution
            z = origin[2] + (cz * size + k + 0.5) * resolution
            if abs(x - centre[0]) > reach or abs(y - centre[1]) > reach or z > centre[2] + 0.5:
                continue
            key = (int(math.floor((x - origin[0]) / resolution)), int(math.floor((y - origin[1]) / resolution)))
            if z > columns.get(key, -1e9):
                columns[key] = z
    return columns, origin, resolution


def read(run: str) -> str:
    directory = resolve(run)
    name = directory.name
    try:
        with open(directory / "gz_pose.csv", encoding="utf-8") as source:
            truth = np.array([[float(v) for v in row[:8]] for row in csv.reader(source) if len(row) >= 9])
    except (OSError, ValueError):
        return f"{name}: no truth"
    if len(truth) < 500:
        return f"{name}: no flight"
    t, z = truth[:, 0], truth[:, 3]
    step = max(1, int(round(0.1 / max(np.median(np.diff(t)), 1e-3))))
    vz = np.gradient(z[::step], t[::step])
    ts = t[::step]
    descending = np.flatnonzero(vz < -0.15)
    if len(descending) == 0:
        return f"{name}: no descent"
    last = descending[-1]
    rest = None
    for k in range(last, len(vz) - 5):
        if np.all(np.abs(vz[k:k + 5]) < 0.05):
            rest = k
            break
    if rest is None:
        return f"{name}: {world_of(directory)}; did not land (no rest after its last descent)"
    touch_t = ts[rest]
    before = (ts >= touch_t - 0.5) & (ts <= touch_t)
    speed = float(-vz[before].min()) if before.any() else float("nan")
    at = min(int(np.searchsorted(t, touch_t + 2.0)), len(t) - 1)
    w, x, y, qz = truth[at, 4:8]
    up_z = 1.0 - 2.0 * (x * x + y * y)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, up_z))))
    log = directory / "ros_drone_nav.log"
    reported = False
    if log.exists():
        with open(log, encoding="utf-8", errors="ignore") as source:
            reported = any("VEHICLE_DESTROYED" in line and "collision_crash_node" in line for line in source)
    uneven = tilt >= TIP_DEG
    memory = "no memory record"
    track = directory / "mppi" / "mppi_track.jsonl"
    snapshots = sorted(directory.glob("raw_snapshot_3d_revision_*.json"),
                       key=lambda p: int(p.stem.rsplit("_", 1)[-1]))
    if track.exists() and snapshots:
        centre = None
        with open(track, encoding="utf-8") as source:
            for line in source:
                try:
                    centre = np.array(json.loads(line)["p"], dtype=float)
                except (ValueError, KeyError):
                    continue
        if centre is not None:
            columns, origin, resolution = floor_heights(snapshots[-1], centre)
            ci, cj = int(math.floor((centre[0] - origin[0]) / resolution)), int(math.floor((centre[1] - origin[1]) / resolution))
            under = [columns[(i, j)] for i in range(ci - 2, ci + 3) for j in range(cj - 2, cj + 3)
                     if (i, j) in columns and math.hypot(i - ci, j - cj) * resolution <= FOOTPRINT_M]
            spread = (max(under) - min(under)) if under else float("nan")
            reach = int(round(REACH_M / resolution))
            level = 0
            nearest = float("nan")
            for i in range(ci - reach, ci + reach + 1):
                for j in range(cj - reach, cj + reach + 1):
                    patch = [columns.get((i + a, j + b)) for a in (-1, 0, 1) for b in (-1, 0, 1)]
                    if any(h is None for h in patch) or max(patch) - min(patch) > 1e-6:
                        continue
                    distance = math.hypot(i - ci, j - cj) * resolution
                    if distance <= REACH_M:
                        level += 1
                        nearest = distance if not nearest == nearest else min(nearest, distance)
            memory = (f"the floor under it spread {spread:.2f} m over {len(under)} columns; level patches within "
                      f"{REACH_M:.1f} m {level}, the nearest {nearest:.2f} m")
    return (f"{name}: {world_of(directory)}; rest at {touch_t:.1f} s, touchdown {speed:.2f} m/s, tilt {tilt:.1f} deg"
            f"{', a contact reported' if reported else ''}; {'UNEVEN' if uneven else 'even'}; {memory}")


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    runs = sys.argv[1:]
    workers = max(1, (os.cpu_count() or 4) - 2)
    print(f"# start {time.strftime('%H:%M:%S')} total {len(runs)} workers {workers}", file=sys.stderr)
    with multiprocessing.Pool(workers) as pool:
        for done, line in enumerate(pool.imap(read, runs), start=1):
            print(line, flush=True)
            if done % 50 == 0 or done == len(runs):
                print(f"# {time.strftime('%H:%M:%S')} done {done} of {len(runs)}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())

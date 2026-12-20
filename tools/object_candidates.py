#!/usr/bin/env python3
"""object_candidates.py [--grid G] [--scenario S] [--distance D] [--box W L H] [--out PLACE.md] | --existing [MARGIN]

Where an object for the inspection (roadmap item 47) can stand in a world, by the world's truth. Host (SciPy).

Default: the places of a box set down by a scenario (scripts/scenario_objects.py), W by L in plan and H tall. A
place is a box that stands on one floor of the truth (every cell under its footprint is a floor's top), is free
itself, and has a free shell round its four sides and over it as wide as the inspection needs: the distance D, the
2.5 m the approach to a viewpoint stands farther out, and the clearance law's 0.82 m round that (with the distance
and the law alone, r5598 and r5599 stood by a ladder 3.4 m from a face: a strip of the face had no viewpoint whose
approach kept the law). The shell holds space the body fits in (nothing of
the truth within 0.82 m) that is joined to the scenario's start, and holds neither the start's column (a metre
round it) nor the straight line from the start to the first goal in plan, so that the scenario's own flight is
left its way. Printed: for a ladder of sizes, how many places each has and how long its side faces take to frame
(2.9 frames a square metre and 13 s a frame on the lidar set, read in r5495 and r5496, whose wall of 24 m2 took 68
and 72 frames); for the box asked, its place nearest the start with the path to it (steps of the truth's grid
through the space the body fits in). --out writes the same as a Markdown page.

--existing: the free-standing objects the truth already holds, by horizontal layers (the search of 2026-12-13 that
found none in Urban, where the hall's ring of walls is one connected volume): a component of a layer 3 to 30 m
across with nothing else within MARGIN (3.05 m) of its box; layers that follow one another are one object, kept
from 3 m tall.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

REPOSITORY = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPOSITORY / "scripts"))
from validate_static_cooperative_scenario import CHUNK_SIZE, Occupancy3D  # noqa: E402

CLEARANCE_M = 0.82
APPROACH_M = 2.5
FRAMES_PER_M2 = 2.9
SECONDS_PER_FRAME = 13.0
LADDER_M = ((5.0, 5.0, 3.0), (4.0, 4.0, 3.0), (4.0, 3.0, 3.0), (3.0, 3.0, 3.0), (2.0, 2.0, 2.0))


def dense_truth(path: Path):
    grid = Occupancy3D.load(path)
    bounds = grid.bounds
    dense = np.zeros((bounds.width, bounds.height, bounds.depth), dtype=bool)
    for (ci, cj, ck), words in grid.chunks.items():
        bits = np.unpackbits(np.array(words, dtype="<u8").view(np.uint8), bitorder="little")[: CHUNK_SIZE ** 3]
        block = bits.reshape(CHUNK_SIZE, CHUNK_SIZE, CHUNK_SIZE).transpose(2, 1, 0).astype(bool)
        i0, j0, k0 = ci * CHUNK_SIZE, cj * CHUNK_SIZE, ck * CHUNK_SIZE
        i1 = min(i0 + CHUNK_SIZE, bounds.width)
        j1 = min(j0 + CHUNK_SIZE, bounds.height)
        k1 = min(k0 + CHUNK_SIZE, bounds.depth)
        dense[i0:i1, j0:j1, k0:k1] = block[: i1 - i0, : j1 - j0, : k1 - k0]
    origin = np.array([bounds.origin_x_m, bounds.origin_y_m, bounds.origin_z_m])
    return dense, origin, bounds.resolution_m


def summed(volume: np.ndarray) -> np.ndarray:
    table = np.zeros(tuple(side + 1 for side in volume.shape), dtype=np.int32)
    table[1:, 1:, 1:] = volume.cumsum(0, dtype=np.int32).cumsum(1, dtype=np.int32).cumsum(2, dtype=np.int32)
    return table


def window(table: np.ndarray, a: int, b: int, c: int) -> np.ndarray:
    """The sum over every a x b x c window; an index is the window's low corner."""
    return (table[a:, b:, c:] - table[:-a, b:, c:] - table[a:, :-b, c:] - table[a:, b:, :-c]
            + table[:-a, :-b, c:] + table[:-a, b:, :-c] + table[a:, :-b, :-c] - table[:-a, :-b, :-c])


def crosses(low, high, start, goal) -> np.ndarray:
    """Whether the segment start-goal in plan meets each rectangle [low, high] (arrays of corners)."""
    hit = np.zeros(len(low), dtype=bool)
    for share in np.linspace(0.0, 1.0, 400):
        point = start + share * (goal - start)
        hit |= np.all((low <= point) & (point <= high), axis=1)
    return hit


class Places:
    def __init__(self, grid: Path, scenario: Path, distance_m: float) -> None:
        dense, origin, self.res = dense_truth(grid)
        data = json.loads(scenario.read_text())
        self.pad = np.array(data["vehicle"]["map_start_m"], dtype=float)
        self.start = self.pad + np.array([0.0, 0.0, 2.0])
        self.goal = np.array(data["mission_goal_sequence_m"][0], dtype=float)
        low = np.maximum(np.floor((np.minimum(self.start, self.goal) - [45.0, 45.0, 14.0] - origin) / self.res).astype(int), 0)
        high = np.minimum(np.ceil((np.maximum(self.start, self.goal) + [45.0, 45.0, 14.0] - origin) / self.res).astype(int),
                          dense.shape)
        self.occupied = dense[low[0]:high[0], low[1]:high[1], low[2]:high[2]]
        self.corner = origin + low * self.res
        self.margin = int(np.ceil((distance_m + APPROACH_M + CLEARANCE_M) / self.res))
        fits = ndimage.distance_transform_edt(~self.occupied) * self.res >= CLEARANCE_M
        labels, _ = ndimage.label(fits)
        self.start_cell = tuple(np.floor((self.start - self.corner) / self.res).astype(int))
        self.reach = labels == labels[self.start_cell]
        self.occupied_table = summed(self.occupied)
        self.reach_table = summed(self.reach)
        floor_top = self.occupied[:, :, :-1] & ~self.occupied[:, :, 1:]
        self.floor_table = np.zeros((floor_top.shape[0] + 1, floor_top.shape[1] + 1, floor_top.shape[2]), dtype=np.int32)
        self.floor_table[1:, 1:, :] = floor_top.cumsum(0, dtype=np.int32).cumsum(1, dtype=np.int32)

    def of(self, width_m: float, length_m: float, height_m: float) -> np.ndarray:
        """The base centres (x, y, z of the floor's top) of the boxes of the size that have a place."""
        w, l, h = (int(round(side / self.res)) for side in (width_m, length_m, height_m))
        m = self.margin
        shell = (w + 2 * m, l + 2 * m, h + m)
        if any(side >= limit for side, limit in zip(shell, self.occupied.shape)):
            return np.empty((0, 3))
        free = window(self.occupied_table, *shell) == 0
        table = self.floor_table
        under = (table[w:, l:, :] - table[:-w, l:, :] - table[w:, :-l, :] + table[:-w, :-l, :]) == w * l
        ok = np.zeros_like(free)
        ni, nj, nk = free.shape
        sub = under[m:m + ni, m:m + nj, :]
        levels = min(nk - 1, sub.shape[2])
        ok[:sub.shape[0], :sub.shape[1], 1:levels + 1] = (free[:sub.shape[0], :sub.shape[1], 1:levels + 1]
                                                         & sub[:, :, 0:levels])
        ok &= window(self.reach_table, *shell)[:ni, :nj, :nk] > 0
        found = np.argwhere(ok)
        if len(found) == 0:
            return np.empty((0, 3))
        low = self.corner[:2] + (found[:, :2] - 1.0 / self.res) * self.res
        high = self.corner[:2] + (found[:, :2] + np.array(shell[:2]) + 1.0 / self.res) * self.res
        keep = ~np.all((low <= self.start[:2]) & (self.start[:2] <= high), axis=1)
        keep &= ~crosses(low, high, self.start[:2], self.goal[:2])
        found = found[keep]
        return self.corner + (found + np.array([m + w / 2.0, m + l / 2.0, 0.0])) * self.res

    def path_m(self, centre: np.ndarray, width_m: float, length_m: float) -> float:
        """The steps of the grid from the start to the box's shell through the space the body fits in."""
        reached = np.zeros_like(self.reach)
        reached[self.start_cell] = True
        half = np.array([width_m, length_m]) / 2.0 + self.margin * self.res
        low = np.floor((np.append(centre[:2] - half, centre[2]) - self.corner) / self.res).astype(int)
        high = np.ceil((np.append(centre[:2] + half, centre[2] + 3.0) - self.corner) / self.res).astype(int)
        for step in range(1, 4000):
            grown = ndimage.binary_dilation(reached) & self.reach
            if grown[low[0]:high[0], low[1]:high[1], low[2]:high[2]].any():
                return step * self.res
            if grown.sum() == reached.sum():
                break
            reached = grown
        return float("nan")


def existing(grid: Path, margin_m: float) -> int:
    dense, origin, res = dense_truth(grid)
    margin = int(np.ceil(margin_m / res))
    layers: dict[int, list] = {}
    for k in range(dense.shape[2]):
        labels, count = ndimage.label(dense[:, :, k])
        if count == 0:
            continue
        for index, box in enumerate(ndimage.find_objects(labels), start=1):
            low = np.array([box[0].start, box[1].start])
            high = np.array([box[0].stop, box[1].stop])
            extent = (high - low) * res
            if extent.min() < 3.0 or extent.max() > 30.0:
                continue
            a = np.maximum(low - margin, 0)
            c = np.minimum(high + margin, dense.shape[:2])
            region = labels[a[0]:c[0], a[1]:c[1]]
            if np.any((region != 0) & (region != index)):
                continue
            layers.setdefault(k, []).append((low, high))
    objects: list[dict] = []
    for k in sorted(layers):
        for low, high in layers[k]:
            for known in objects:
                if known["k1"] == k - 1 and np.all(np.minimum(known["hi"], high) > np.maximum(known["lo"], low)):
                    known["k1"] = k
                    known["lo"] = np.minimum(known["lo"], low)
                    known["hi"] = np.maximum(known["hi"], high)
                    break
            else:
                objects.append({"k0": k, "k1": k, "lo": low, "hi": high})
    tall = [o for o in objects if (o["k1"] - o["k0"] + 1) * res >= 3.0]
    print(f"{len(tall)} free-standing objects at least 3 m tall")
    for o in tall:
        low = np.array([*(origin[:2] + o["lo"] * res), origin[2] + o["k0"] * res])
        high = np.array([*(origin[:2] + o["hi"] * res), origin[2] + (o["k1"] + 1) * res])
        extent = high - low
        print(f"box ({low[0]:.2f}, {low[1]:.2f}, {low[2]:.2f}) to ({high[0]:.2f}, {high[1]:.2f}, {high[2]:.2f}); "
              f"extent {extent[0]:.2f} x {extent[1]:.2f} x {extent[2]:.2f} m")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--grid", type=Path, default=REPOSITORY / "log/tools/truth25/urban_r025.occupancy3d")
    parser.add_argument("--scenario", type=Path, default=REPOSITORY
                        / "drone_city_nav/config/urban_circuit_practice_01_point_to_point_scenario.json")
    parser.add_argument("--distance", type=float, default=1.5)
    parser.add_argument("--box", type=float, nargs=3, default=(4.0, 3.0, 3.0), metavar=("W", "L", "H"))
    parser.add_argument("--out", type=Path)
    parser.add_argument("--existing", type=float, nargs="?", const=3.05)
    args = parser.parse_args()
    if args.existing is not None:
        return existing(args.grid, args.existing)

    places = Places(args.grid, args.scenario, args.distance)
    shell_m = places.margin * places.res
    lines = [f"Truth {args.grid.name}; scenario {args.scenario.name}: the start ({places.pad[0]:.3f}, {places.pad[1]:.3f}, "
             f"{places.pad[2]:.2f}), the first goal ({places.goal[0]:.2f}, {places.goal[1]:.2f}, {places.goal[2]:.2f}); "
             f"distance {args.distance} m, shell {shell_m:.2f} m (the distance, the approach's {APPROACH_M} m and "
             f"{CLEARANCE_M} m, to the grid's step).", "",
             "| Box, m (W x L x H) | Places | On the floors, m | Side faces, m2 | Frames and time on the lidar set |",
             "|---|---|---|---|---|"]
    sizes = list(LADDER_M)
    if tuple(args.box) not in sizes:
        sizes.append(tuple(args.box))
    for width, length, height in sizes:
        centres = np.concatenate([places.of(width, length, height)]
                                 + ([places.of(length, width, height)] if width != length else []))
        sides = 2.0 * (width + length) * height
        frames = FRAMES_PER_M2 * sides
        floors = ", ".join(f"{z:.2f}" for z in sorted(set(np.round(centres[:, 2], 2)))) if len(centres) else "-"
        lines.append(f"| {width:g} x {length:g} x {height:g} | {len(centres)} | {floors} | {sides:.0f} | "
                     f"{frames:.0f} frames, {frames * SECONDS_PER_FRAME / 60.0:.0f} min |")
    width, length, height = args.box
    best = None
    for w, l in ((width, length), (length, width)) if width != length else ((width, length),):
        centres = places.of(w, l, height)
        if len(centres) == 0:
            continue
        cost = np.linalg.norm(centres[:, :2] - places.start[:2], axis=1) + 100.0 * np.abs(centres[:, 2] - places.pad[2])
        index = int(np.argmin(cost))
        if best is None or cost[index] < best[0]:
            best = (float(cost[index]), centres[index], w, l)
    lines.append("")
    if best is None:
        lines.append(f"The box {width:g} x {length:g} x {height:g} m has no place.")
    else:
        _, centre, w, l = best
        low = (centre[0] - w / 2.0, centre[1] - l / 2.0, centre[2])
        high = (centre[0] + w / 2.0, centre[1] + l / 2.0, centre[2] + height)
        lines.append(
            f"Chosen: the box {w:g} x {l:g} x {height:g} m (x by y by z) on the floor at z {centre[2]:.2f}, its base's "
            f"centre ({centre[0]:.3f}, {centre[1]:.3f}, {centre[2]:.3f}), its corners ({low[0]:.3f}, {low[1]:.3f}, "
            f"{low[2]:.3f}) and ({high[0]:.3f}, {high[1]:.3f}, {high[2]:.3f}); of the places on the start's floor the "
            f"nearest the start, {np.linalg.norm(centre[:2] - places.start[:2]):.1f} m from it in plan; the path from the "
            f"start to its shell {places.path_m(centre, w, l):.1f} m of grid steps.")
    text = "\n".join(lines) + "\n"
    print(text, end="")
    if args.out is not None:
        args.out.write_text(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())

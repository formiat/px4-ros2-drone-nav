#!/usr/bin/env python3
"""truth_with_box.py GRID OUT XMIN YMIN ZMIN XMAX YMAX ZMAX: a copy of a world's truth grid with a solid box in it.

An object a scenario sets down in a running world (scripts/scenario_objects.py; the inspection's object of roadmap
item 47) is not in the world's file, and so not in the world's truth voxelization. Its truth is its geometry: OUT
is GRID with every voxel whose centre lies in the box occupied. GRID is not changed, and neither is the world's
file: every measure of a flight with the object (the coverage, the distances, the body's true clearance, the proof
that a point is inside the world) reads the copy. Printed and written beside OUT (.json): the box, the voxels it
added and those that were occupied already (none where the box stands in free space), and the box's volume in
voxels, which the added count equals to a voxel a face where the box's faces lie on the grid's planes.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from survey_map import write_occupancy3d  # noqa: E402
from validate_static_cooperative_scenario import CHUNK_SIZE, Occupancy3D  # noqa: E402


def with_box(grid: Occupancy3D, low_m, high_m) -> tuple[dict, int, int]:
    """The grid's chunks with the box's voxels set; the voxels added and those already occupied."""
    bounds = grid.bounds
    origin = (bounds.origin_x_m, bounds.origin_y_m, bounds.origin_z_m)
    size = (bounds.width, bounds.height, bounds.depth)
    # The first and the last voxel along each axis whose centre lies in [low, high).
    first = [max(0, math.ceil((low - start) / bounds.resolution_m - 0.5)) for low, start in zip(low_m, origin)]
    last = [min(cells - 1, math.ceil((high - start) / bounds.resolution_m - 0.5) - 1)
            for high, start, cells in zip(high_m, origin, size)]
    chunks = {index: list(words) for index, words in grid.chunks.items()}
    added = already = 0
    for z in range(first[2], last[2] + 1):
        for y in range(first[1], last[1] + 1):
            for x in range(first[0], last[0] + 1):
                index = (x // CHUNK_SIZE, y // CHUNK_SIZE, z // CHUNK_SIZE)
                words = chunks.setdefault(index, [0] * (CHUNK_SIZE ** 3 // 64))
                bit = ((z % CHUNK_SIZE) * CHUNK_SIZE + y % CHUNK_SIZE) * CHUNK_SIZE + x % CHUNK_SIZE
                if words[bit // 64] >> (bit % 64) & 1:
                    already += 1
                else:
                    words[bit // 64] |= 1 << (bit % 64)
                    added += 1
    return chunks, added, already


def main() -> int:
    if len(sys.argv) != 9:
        print(__doc__, file=sys.stderr)
        return 2
    source, out = Path(sys.argv[1]), Path(sys.argv[2])
    low = [float(value) for value in sys.argv[3:6]]
    high = [float(value) for value in sys.argv[6:9]]
    grid = Occupancy3D.load(source)
    bounds = grid.bounds
    chunks, added, already = with_box(grid, low, high)
    header = {"resolution_m": bounds.resolution_m,
              "origin_m": [bounds.origin_x_m, bounds.origin_y_m, bounds.origin_z_m],
              "shape_cells": [bounds.width, bounds.height, bounds.depth]}
    before = sum(bin(word).count("1") for words in grid.chunks.values() for word in words)
    # The header's fingerprint names the content: the source's count and the box's make another.
    occupied = write_occupancy3d(out, header, list(chunks.items()), (before << 24) ^ added ^ 0xB0C5)
    volume = round(math.prod((h - l) / bounds.resolution_m for l, h in zip(low, high)))
    record = {"source": str(source), "box_m": [low, high], "resolution_m": bounds.resolution_m,
              "occupied_before": before, "occupied_after": occupied, "added": added, "already_occupied": already,
              "box_volume_voxels": volume}
    out.with_suffix(".json").write_text(json.dumps(record, indent=2) + "\n")
    print(json.dumps(record))
    return 0 if occupied == before + added else 1


if __name__ == "__main__":
    sys.exit(main())

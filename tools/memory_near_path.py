#!/usr/bin/env python3
"""memory_near_path.py [--reach=M] [--grid=PATH] SNAPSHOT GZ_POSE_CSV [SNAPSHOT GZ_POSE_CSV...]: what an obstacle
memory holds beside the way the vehicle flew (roadmap item 43 point 4, specification K97). Of the memory's occupied
voxels (a raw snapshot of a flight or of `tools/replay_memory.sh`) those within `--reach` (1 m) of the flight's true
body centres (`gz_pose.csv`, base_link 0.24 m over the model's origin) are counted by the truth grid (the urban
0.25 m grid of `log/tools/truth25` unless `--grid=` names another): the world's (truth within 0.5 m of the voxel)
and not the world's (none: the vehicle's own returns laid into the memory, or a surface laid off its place), each by
half a metre of distance from the way. A self filter that lets the vehicle's own returns through shows in the
second count; one that takes the world's shows in the first. Host (SciPy)."""
import csv
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

REPOSITORY = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPOSITORY / "scripts"))
import survey_coverage  # noqa: E402

BASE_LINK_HEIGHT_M = 0.24


def main():
    reach = 1.0
    grid = REPOSITORY / "log/tools/truth25/urban_r025.occupancy3d"
    paths = []
    for argument in sys.argv[1:]:
        if argument.startswith("--reach="):
            reach = float(argument.split("=", 1)[1])
        elif argument.startswith("--grid="):
            grid = Path(argument.split("=", 1)[1])
        else:
            paths.append(Path(argument))
    if not paths or len(paths) % 2:
        sys.exit(__doc__)
    for snapshot, pose_path in zip(paths[::2], paths[1::2]):
        _, resolution, origin, _, occupied = survey_coverage.load_memory(snapshot, None)
        truth = survey_coverage.load_truth(grid, resolution, origin, occupied.shape)
        truth_distance = ndimage.distance_transform_edt(~truth) * resolution
        way = np.zeros(occupied.shape, bool)
        for row in csv.reader(open(pose_path)):
            cell = np.floor((np.array([float(row[1]), float(row[2]), float(row[3]) + BASE_LINK_HEIGHT_M]) - origin)
                            / resolution).astype(int)
            if all(0 <= cell[axis] < occupied.shape[axis] for axis in range(3)):
                way[tuple(cell)] = True
        way_distance = ndimage.distance_transform_edt(~way) * resolution
        print(f"{snapshot}: occupied {int(occupied.sum())}; within {reach:.1f} m of the way flown:")
        edge = 0.0
        while edge < reach - 1.0e-9:
            band = occupied & (way_distance > edge) & (way_distance <= min(edge + 0.5, reach))
            worlds = int((band & (truth_distance <= 0.5 + 1.0e-9)).sum())
            print(f"   {edge:.1f} to {min(edge + 0.5, reach):.1f} m: the world's {worlds}, not the world's "
                  f"{int(band.sum()) - worlds}")
            edge += 0.5


if __name__ == "__main__":
    main()

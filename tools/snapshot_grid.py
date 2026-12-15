#!/usr/bin/env python3
"""snapshot_grid.py SNAPSHOT.json OUT: a flight's raw snapshot of the obstacle memory
(`log/runs/RUN/raw_snapshot_3d_revision_N.json`, the box about the vehicle a run keeps every few hundred revisions) as
the grid the planner probe reads (`drone_city_nav/tools/persistent_planner_probe.cpp`), as `tools/memory_grid.py`
writes it from a bag: the header "origin_x origin_y origin_z resolution width height depth chunk_size chunk_count",
then a line a chunk, "x y z" with the observed words and the occupied words in hexadecimal. Host, python3 -I."""
import json
import sys


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    with open(sys.argv[1], encoding="utf-8") as stream:
        snapshot = json.load(stream)
    grid, chunks = snapshot["grid"], snapshot["chunks"]
    head = [*grid["origin_m"], grid["resolution_m"], *grid["shape_cells"], grid["chunk_size_cells"], len(chunks)]
    with open(sys.argv[2], "w", encoding="utf-8") as out:
        out.write(" ".join(str(value) for value in head) + "\n")
        for chunk in chunks:
            words = [word.lower().removeprefix("0x")
                     for word in (*chunk["observed_words_hex"], *chunk["occupied_words_hex"])]
            out.write(" ".join(str(index) for index in chunk["index"]) + " " + " ".join(words) + "\n")
    print(f"{len(chunks)} chunks, bounds {snapshot['selection'].get('bounds_m')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

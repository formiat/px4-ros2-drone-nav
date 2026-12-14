#!/usr/bin/env python3
"""survey_choices.py RUN_DIR...: where a survey's flight took its frontier clusters (the register's row of the
survey's ways and box).

Reads each flight's ros_drone_nav.log (the SURVEY_FRONTIER chosen lines, SURVEY_GOAL_REACHED, SURVEY_DONE) and
the volume of the scenario its ros_launch_args.txt names. One line a flight: how long the survey ran from its
first choice and whether it ended, the clusters chosen and the goals reached, how many clusters held 20 cells or
fewer, how many had their centroid outside the volume, the centroids' lowest height, the choices whose way to the
vantage was over 50 m (their number, the ways' sum, how many of them for a cluster of 20 cells or fewer), and,
with several flights given, how many of its clusters lay farther than 5 m from every cluster the other flights
chose (the part of the world this flight alone surveyed). Host, repository root.
"""
import json
import math
import re
import sys

CHOSEN = re.compile(r"\[(\d+\.\d+)\] \[survey_mission_node\]: SURVEY_FRONTIER chosen "
                    r"centroid=\(([-\d.]+),([-\d.]+),([-\d.]+)\) .*? cells=(\d+) route_m=([\d.]+)")
STAMP = re.compile(r"\[(\d+\.\d+)\] \[survey_mission_node\]")
SCENARIO = re.compile(r"point_to_point_scenario_path:=/workspace/(\S+)")
ALONE_M = 5.0
LONG_WAY_M = 50.0
SMALL_CELLS = 20


def read(run_dir):
    with open(f"{run_dir}/ros_launch_args.txt", encoding="utf-8") as stream:
        scenario = SCENARIO.search(stream.read()).group(1)
    with open(scenario, encoding="utf-8") as stream:
        volume = json.load(stream)["survey_volume_m"]
    chosen = []
    reached = 0
    done = False
    last_s = 0.0
    with open(f"{run_dir}/ros_drone_nav.log", encoding="utf-8", errors="replace") as stream:
        for line in stream:
            if "SURVEY_" not in line:
                continue
            stamp = STAMP.search(line)
            if stamp:
                last_s = float(stamp.group(1))
            match = CHOSEN.search(line)
            if match:
                chosen.append((float(match.group(1)), tuple(float(match.group(i)) for i in (2, 3, 4)),
                               int(match.group(5)), float(match.group(6))))
            elif "SURVEY_GOAL_REACHED" in line:
                reached += 1
            elif "SURVEY_DONE" in line:
                done = True
    return {"name": run_dir.rstrip("/").rsplit("/", 1)[-1], "volume": volume, "chosen": chosen,
            "reached": reached, "done": done, "last_s": last_s}


flights = [read(run_dir) for run_dir in sys.argv[1:]]
for flight in flights:
    chosen = flight["chosen"]
    if not chosen:
        print(f"{flight['name']}: no cluster chosen")
        continue
    low, high = flight["volume"][:3], flight["volume"][3:]
    outside = sum(1 for _, centroid, _, _ in chosen
                  if any(c < a or c > b for c, a, b in zip(centroid, low, high)))
    others = [centroid for other in flights if other is not flight for _, centroid, _, _ in other["chosen"]]
    long_ways = [(cells, way_m) for _, _, cells, way_m in chosen if way_m > LONG_WAY_M]
    alone = sum(1 for _, centroid, _, _ in chosen
                if all(math.dist(centroid, other) > ALONE_M for other in others)) if others else None
    print(f"{flight['name']}: the survey ran {flight['last_s'] - chosen[0][0]:.0f} s from its first choice and "
          f"{'ended' if flight['done'] else 'did not end'}; clusters chosen {len(chosen)}, goals reached "
          f"{flight['reached']}; of {SMALL_CELLS} cells or fewer "
          f"{sum(1 for _, _, cells, _ in chosen if cells <= SMALL_CELLS)}; centroid outside the volume {outside}; "
          f"the lowest centroid {min(c[2] for _, c, _, _ in chosen):.1f} m; ways over {LONG_WAY_M:.0f} m "
          f"{len(long_ways)}, {sum(way_m for _, way_m in long_ways):.0f} m together, "
          f"{sum(1 for cells, _ in long_ways if cells <= SMALL_CELLS)} of them for a cluster of {SMALL_CELLS} cells "
          f"or fewer"
          + (f"; farther than {ALONE_M:.0f} m from every cluster of the other flights {alone}"
             if alone is not None else ""))

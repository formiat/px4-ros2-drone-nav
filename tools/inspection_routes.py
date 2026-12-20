#!/usr/bin/env python3
"""inspection_routes.py RUN_DIR [--normal=NX,NY,NZ]: how far the inspection flew for each of its viewpoints.

From RUN_DIR's ros_drone_nav.log (or .log.gz): the survey node's INSPECTION_STARTED (the object's box and the
distance), every INSPECTION_VIEWPOINT (its place, its approach and its surface's normal), the goals the node sent
for it (SURVEY_COMMAND sent='goal ...': the approach, then the viewpoint), the planner's first certified route to
each goal after it was taken (PRODUCTION_MPPI_ROUTE3D with a later mission_epoch, route_certified=true and
route_reaches_mission_goal=true: its path_length_m), and what became of the viewpoint (INSPECTION_FRAME or
INSPECTION_VIEWPOINT_SKIPPED), with the seconds from the goal to that.

Printed: a row a viewpoint; the object's bound of roadmap item 47's path rule, the perimeter in plan of the box
grown by the distance plus the box's height; how many viewpoints' approaches had a certified route longer than
the bound and the longest route among those not over it. With --normal (the face the operator means), the
viewpoints whose surface's normal is more than 45 degrees from it are counted apart, as the far side's.
"""
from __future__ import annotations

import gzip
import math
import re
import sys
from pathlib import Path

STAMP = re.compile(r"\[(\d+\.\d+)\]")
TRIPLE = r"\(([-\d.]+),([-\d.]+),([-\d.]+)\)"


def lines_of(run: Path):
    path = run / "ros_drone_nav.log"
    if path.exists():
        return path.open(errors="ignore")
    return gzip.open(run / "ros_drone_nav.log.gz", "rt", errors="ignore")


def main() -> int:
    arguments = [a for a in sys.argv[1:] if not a.startswith("--")]
    named = dict(a[2:].split("=", 1) for a in sys.argv[1:] if a.startswith("--") and "=" in a)
    if len(arguments) != 1:
        print(__doc__, file=sys.stderr)
        return 2
    face = [float(v) for v in named["normal"].split(",")] if "normal" in named else None
    box = distance = None
    viewpoints: list[dict] = []
    current = None
    epoch = 0
    waiting = None          # the goal whose first certified route is looked for: (viewpoint, stage, epoch then)
    with lines_of(Path(arguments[0])) as stream:
        for line in stream:
            if "INSPECTION_" not in line and "SURVEY_COMMAND sent='goal" not in line and "ROUTE3D" not in line:
                continue
            stamp = STAMP.search(line)
            if stamp is None:
                continue
            now = float(stamp.group(1))
            if "PRODUCTION_MPPI_ROUTE3D" in line:
                found = re.search(r"mission_epoch=(\d+)", line)
                if found is None:
                    continue
                epoch = int(found.group(1))
                if (waiting is not None and epoch > waiting[2] and "route_certified=true" in line
                        and "route_reaches_mission_goal=true" in line):
                    length = re.search(r"path_length_m=([-\d.]+)", line)
                    waiting[0].setdefault("route_m", {})[waiting[1]] = float(length.group(1))
                    waiting = None
                continue
            if "INSPECTION_STARTED" in line:
                found = re.search(rf"box={TRIPLE}\.\.{TRIPLE} distance_m=([-\d.]+)", line)
                box = [float(v) for v in found.groups()[:6]]
                distance = float(found.group(7))
            elif "INSPECTION_VIEWPOINT index=" in line:
                found = re.search(rf"index=(\d+) position={TRIPLE} approach={TRIPLE} normal={TRIPLE}", line)
                values = [float(v) for v in found.groups()[1:]]
                current = {"index": int(found.group(1)), "position": values[0:3], "approach": values[3:6],
                           "normal": values[6:9], "planned": now, "goals": 0}
                viewpoints.append(current)
            elif "SURVEY_COMMAND sent='goal" in line and current is not None and "end" not in current:
                if current["goals"] < 2 and waiting is None:
                    stage = "approach" if current["goals"] == 0 else "viewpoint"
                    current.setdefault("sent", now)
                    waiting = (current, stage, epoch)
                    current["goals"] += 1
            elif "INSPECTION_FRAME index=" in line and current is not None:
                current["end"] = ("frame", now)
                waiting = None
            elif "INSPECTION_VIEWPOINT_SKIPPED" in line and current is not None:
                current["end"] = ("skipped " + re.search(r"stage=(\w+)", line).group(1), now)
                waiting = None
    if box is None:
        print("no INSPECTION_STARTED")
        return 1
    extent = [box[3] - box[0], box[4] - box[1], box[5] - box[2]]
    bound = 2.0 * ((extent[0] + 2.0 * distance) + (extent[1] + 2.0 * distance)) + extent[2]
    print(f"box ({box[0]:.2f}, {box[1]:.2f}, {box[2]:.2f}) to ({box[3]:.2f}, {box[4]:.2f}, {box[5]:.2f}), distance "
          f"{distance:.2f} m; the bound {bound:.2f} m (the perimeter of the box grown by the distance, "
          f"{bound - extent[2]:.2f} m, and its height {extent[2]:.2f} m)")
    print("index normal(x,y,z) far_side route_to_approach_m route_to_viewpoint_m end seconds")
    over = far = far_over = 0
    longest_under = 0.0
    for viewpoint in viewpoints:
        normal = viewpoint["normal"]
        behind = face is not None and sum(a * b for a, b in zip(normal, face)) < math.sqrt(0.5) - 0.01
        routes = viewpoint.get("route_m", {})
        approach = routes.get("approach", float("nan"))
        end = viewpoint.get("end", ("open", viewpoint.get("sent", viewpoint["planned"])))
        seconds = end[1] - viewpoint.get("sent", viewpoint["planned"])
        far += behind
        if approach > bound:
            over += 1
            far_over += behind
        elif approach == approach:
            longest_under = max(longest_under, approach)
        print(f"{viewpoint['index']:3d} ({normal[0]:+.2f},{normal[1]:+.2f},{normal[2]:+.2f}) "
              f"{'far' if behind else '-':>4} {approach:8.2f} {routes.get('viewpoint', float('nan')):8.2f} "
              f"{end[0]:>17} {seconds:7.1f}")
    print(f"viewpoints {len(viewpoints)}; approaches with a certified route over the bound {over}; the longest route "
          f"not over it {longest_under:.2f} m" + (f"; far side {far}, of them over the bound {far_over}" if face else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())

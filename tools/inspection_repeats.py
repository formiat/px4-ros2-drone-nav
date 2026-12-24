#!/usr/bin/env python3
"""inspection_repeats.py [--box=X0,Y0,Z0,X1,Y1,Z1] [--near=M] [--far=M] RUN...: what an inspection's repeated
viewpoints cost and where they come from (roadmap item 47; specification K110, K132).

A viewpoint the vehicle rests at with the scan's range off the ordered distance d is flown again from its approach
(`INSPECTION_VIEWPOINT_AGAIN`). For each run (log/runs/RUN: ros_drone_nav.log, gz_pose.csv):

- the frames, the viewpoints flown again and the repeats; the time a frame on the simulation clock (the frames'
  own `stamp_ns`, first to last, over the frames less one), what a repeat costs (to the next frame or repeat) and
  the time a frame without the repeats;
- each repeat's two terms along the viewpoint's level normal: u, how far short of its viewpoint the vehicle
  rested, and s, where the scan found the surface against where the viewpoint assumed it (the range's excess over
  d is u + s). A repeat whose s alone is within the near trigger is the arrival's;
- whether the vehicle rests as far short the second time as the first: u at the next rest less u at the first.

With the object's box by the truth (--box, the map frame):

- the scan's range less the true distance from base_link (0.24 m over the model's origin) to the box, over every
  rest;
- the viewpoints flown again that stood over the near trigger off d by the truth, and the true distance less d at
  their first rest and at the frame after;
- how far outside the true face the viewpoint's surface point stood (a surface cell held in front of the surface
  sets its viewpoint that much too far), and the share of the plans' surface cells that no plane reached
  (`INSPECTION_PLAN`);
- the first rests against the trigger (--near, --far: too near and too far of d, 0.25 and 0.35 m unless given):
  the viewpoints it would fly again, and over the frames it would take at their first rest the true distance's
  error;
- after the last run, the range less the truth over the rests of all the runs together.
"""
import argparse
import bisect
import csv
import re

import numpy as np

EVENT = re.compile(
    r"\[(\d+\.\d+)\] \[survey_mission_node\]: (INSPECTION_VIEWPOINT(?:_AGAIN)? [^\n]*|INSPECTION_FRAME [^\n]*)")
PLANNED = re.compile(
    r"INSPECTION_VIEWPOINT index=\d+ position=\(([-\d.,]+)\) approach=\([-\d.,]+\) normal=\(([-\d.,]+)\)")
AGAIN = re.compile(r"INSPECTION_VIEWPOINT_AGAIN index=\d+ again=(\d+) range_m=([\d.]+) position=\(([-\d.,]+)\)")
FRAME = re.compile(
    r"INSPECTION_FRAME index=\d+ stamp_ns=(\d+) position=\(([-\d.,]+)\) .*?surface=\(([-\d.,]+)\) "
    r"normal=\([-\d.,]+\) range_m=([-\d.na]+)")


def vector(text):
    return np.array([float(value) for value in text.split(",")])


def percentiles(values, points=(5, 50, 95)):
    return "/".join(f"{np.percentile(values, point):+.2f}" for point in points)


def read_run(run, box):
    """The run's rests, viewpoint by viewpoint: each a dict with its first rest, its repeats and its frame."""
    log = open(f"log/runs/{run}/ros_drone_nav.log", errors="replace").read()
    pose = sorted((float(row[8]), float(row[0]), float(row[1]), float(row[2]), float(row[3]) + 0.24)
                  for row in csv.reader(open(f"log/runs/{run}/gz_pose.csv")))
    walls = [row[0] for row in pose]

    def at(wall):
        return pose[min(max(bisect.bisect_left(walls, wall), 0), len(pose) - 1)]

    def true_distance(wall):
        if box is None:
            return float("nan")
        place = np.array(at(wall)[2:5])
        return float(np.linalg.norm(np.maximum(np.maximum(box[0] - place, place - box[1]), 0.0)))

    distance = float(re.search(r"INSPECTION_STARTED .*?distance_m=([\d.]+)", log).group(1))
    plans = np.array([[int(cells), int(without)] for cells, without in
                      re.findall(r"INSPECTION_PLAN surface_cells=(\d+) without_plane=(\d+)", log)])
    viewpoints = []
    viewpoint = out = None
    current = None
    for match in EVENT.finditer(log):
        wall, text = float(match.group(1)), match.group(2)
        planned = PLANNED.match(text)
        if planned:
            viewpoint = vector(planned.group(1))
            normal = vector(planned.group(2))
            level = np.hypot(normal[0], normal[1])
            out = np.array([normal[0], normal[1], 0.0]) / level if level > 0.0 else None
            current = {"rests": [], "clock": []}
            continue
        if viewpoint is None or out is None or current is None:
            continue
        again = AGAIN.match(text)
        if again:
            moved = vector(again.group(3))
            excess = float(again.group(2)) - distance
            short = float(np.dot(moved - viewpoint, out)) + excess
            current["rests"].append((short, excess, true_distance(wall) - distance))
            current["clock"].append(at(wall)[1])
            viewpoint = moved
            continue
        frame = FRAME.match(text)
        if frame:
            rest = vector(frame.group(2))
            surface = vector(frame.group(3))
            excess = float(frame.group(4)) - distance if frame.group(4) != "nan" else float("nan")
            current["rests"].append((float(np.dot(rest - viewpoint, out)), excess, true_distance(wall) - distance))
            current["clock"].append(at(wall)[1])
            current["stamp_s"] = int(frame.group(1)) / 1.0e9
            if box is not None:
                outside = np.maximum(np.maximum(box[0] - surface, surface - box[1]), 0.0)
                current["surface_outside"] = (float(np.linalg.norm(outside)) if outside.any() else
                                              -float(np.min(np.minimum(surface - box[0], box[1] - surface))))
            viewpoints.append(current)
            viewpoint = None
    return viewpoints, (int(plans[:, 1].sum()), int(plans[:, 0].sum())) if len(plans) else (0, 0)


def report(run, viewpoints, without_plane, box, near, far):
    frames = len(viewpoints)
    repeated = [viewpoint for viewpoint in viewpoints if len(viewpoint["rests"]) > 1]
    repeats = sum(len(viewpoint["rests"]) - 1 for viewpoint in viewpoints)
    seconds = sum(1 for viewpoint in viewpoints if len(viewpoint["rests"]) > 2)
    span = viewpoints[-1]["stamp_s"] - viewpoints[0]["stamp_s"]
    costs = [later - earlier for viewpoint in repeated
             for earlier, later in zip(viewpoint["clock"], viewpoint["clock"][1:])]
    lines = [f"{run}: frames {frames}; viewpoints flown again {len(repeated)} ({repeats} repeats, {seconds} twice); "
             f"time a frame {span / (frames - 1):.1f} s"
             + (f", a repeat costs {np.median(costs):.1f} s at the median, {sum(costs):.0f} s of {span:.0f} s; "
                f"without the repeats {(span - sum(costs)) / (frames - 1):.1f} s a frame" if costs else "")]
    asked = [rest for viewpoint in repeated for rest in viewpoint["rests"][:-1]]
    if asked:
        short = np.array([rest[0] for rest in asked])
        surface = np.array([rest[1] - rest[0] for rest in asked])
        arrival = int((np.abs(surface) <= near).sum())
        lines.append(f"  the repeats by their term: the arrival's {arrival}, the surface's {len(asked) - arrival}; "
                     f"u p5/p50/p95 {percentiles(short)} m, s {percentiles(surface)} m")
        again = np.array([(first[0], second[0]) for viewpoint in repeated
                          for first, second in zip(viewpoint["rests"], viewpoint["rests"][1:])])
        lines.append(f"  the next rest's u less the first's: p5/p50/p95 {percentiles(again[:, 1] - again[:, 0])} m"
                     + (f", correlation {np.corrcoef(again[:, 0], again[:, 1])[0, 1]:+.2f}" if len(again) > 2 else "")
                     + f" ({len(again)} repeats)")
    resting = np.array([rest[0] for viewpoint in viewpoints for rest in viewpoint["rests"][-1:]])
    lines.append(f"  u at the frames: p5/p50/p95 {percentiles(resting)} m; surface cells of the plans that no "
                 f"plane reached: {without_plane[0]} of {without_plane[1]} "
                 f"({100.0 * without_plane[0] / max(without_plane[1], 1):.0f} percent)")
    if box is None:
        return lines
    rests = np.array([rest for viewpoint in viewpoints for rest in viewpoint["rests"] if np.isfinite(rest[1])])
    lines.append(f"  the range less the truth over {len(rests)} rests: p5/p50/p95 "
                 f"{percentiles(rests[:, 1] - rests[:, 2])} m")
    if repeated:
        first = np.array([viewpoint["rests"][0][2] for viewpoint in repeated])
        after = np.array([viewpoint["rests"][-1][2] for viewpoint in repeated])
        outside = np.array([viewpoint["surface_outside"] for viewpoint in repeated])
        lines.append(f"  the viewpoints flown again: {int((np.abs(first) > near).sum())} of {len(repeated)} stood "
                     f"over {near:.2f} m off d by the truth; the true distance less d at their first rest p5/p50/p95 "
                     f"{percentiles(first)} m, at their frame {percentiles(after)} m; their surface point outside "
                     f"the true face {np.median(outside):+.2f} m at the median, over 0.20 m in "
                     f"{int((outside > 0.20).sum())}")
    everything = np.array([viewpoint["surface_outside"] for viewpoint in viewpoints])
    taken = np.array([abs(viewpoint["rests"][-1][2]) for viewpoint in viewpoints])
    lines.append(f"  every frame: the surface point outside the true face p5/p50/p95 {percentiles(everything)} m; "
                 f"the true distance's error from d p50 {np.median(taken):.2f} p95 {np.percentile(taken, 95):.2f} "
                 f"most {taken.max():.2f} m")
    firsts = np.array([viewpoint["rests"][0][1:] for viewpoint in viewpoints
                       if np.isfinite(viewpoint["rests"][0][1])])
    off = (firsts[:, 0] > far) | (firsts[:, 0] < -near)
    kept = np.abs(firsts[~off, 1])
    lines.append(f"  the first rests against the trigger ({near:.2f} m too near, {far:.2f} m too far): "
                 f"{int(off.sum())} of {len(firsts)} flown again; the frames taken at the first rest stand "
                 f"within {np.percentile(kept, 95):.2f} m of d at the 95th percentile and {kept.max():.2f} m at the "
                 f"most by the truth")
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--box", help="the object's box by the truth, X0,Y0,Z0,X1,Y1,Z1 in the map frame")
    parser.add_argument("--near", type=float, default=0.25, help="the trigger too near of d, m")
    parser.add_argument("--far", type=float, default=0.35, help="the trigger too far of d, m")
    parser.add_argument("runs", nargs="+")
    arguments = parser.parse_args()
    box = None
    if arguments.box:
        corners = [float(value) for value in arguments.box.split(",")]
        box = (np.array(corners[:3]), np.array(corners[3:]))
    together = []
    for run in arguments.runs:
        viewpoints, without_plane = read_run(run, box)
        print("\n".join(report(run, viewpoints, without_plane, box, arguments.near, arguments.far)))
        together += [rest[1] - rest[2] for viewpoint in viewpoints for rest in viewpoint["rests"]
                     if np.isfinite(rest[1])]
    if box is not None and len(arguments.runs) > 1:
        print(f"all {len(arguments.runs)} runs: the range less the truth over {len(together)} rests: p5/p50/p95 "
              f"{percentiles(together)} m")


if __name__ == "__main__":
    main()

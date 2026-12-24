#!/usr/bin/env python3
"""branch_choice.py --mouth X0,Y0,X1,Y1 --drop M RUN...: which route the planner took at a branch that leads down.

For every flight (log/runs/RUN): the tick the vehicle first stood in the horizontal box MOUTH (the head of a
ramp or a shaft), every route the planner made executable from 5 s before that tick for two minutes (the track's
`route_generation` against the log's ROUTE_GEOMETRY), and for each of them whether it goes down (its lowest point
more than DROP metres under the level the vehicle came to the mouth on) or stays on the level. For the first route
down and the first route back on the level after it: the simulation time, the vehicle's place and speed, the speed
law that bound the reference at that tick (`limiter`) and the route endpoint's law's value
(`limits.route_endpoint`, the arrival at a certified route's end, specification K134). And the share of the ticks
of the 10 s before the first route down in which the endpoint's or the goal's law was the binding one: whether the
arrival's law set the place or the moment the choice was made from; and how long the vehicle took from one to
three metres under the mouth's level. A summary a flight, then its routes.
"""
import argparse
import json
import re
from pathlib import Path


def route_geometries(log_path):
    routes = {}
    pattern = re.compile(r"ROUTE_GEOMETRY route_generation=(\d+) samples=\d+ stride=\d+ points=(.*)")
    with open(log_path, errors="replace") as log:
        for line in log:
            match = pattern.search(line)
            if match:
                routes[int(match.group(1))] = [
                    tuple(float(value) for value in point.split(","))
                    for point in re.findall(r"\(([^)]*)\)", match.group(2))
                ]
    return routes


def read_track(track_path):
    ticks = []
    with open(track_path) as track:
        for line in track:
            record = json.loads(line)
            ticks.append((record["stamp_ns"] / 1e9, record["p"], record["v"], record["limiter"],
                          record["limits"].get("route_endpoint", -1.0), record["route_generation"]))
    return ticks


def speed(velocity):
    return sum(component * component for component in velocity) ** 0.5


def describe(tick):
    time_s, place, velocity, limiter, endpoint, generation = tick
    return (f"t {time_s:.1f} s at ({place[0]:.1f}, {place[1]:.1f}, {place[2]:.1f}) {speed(velocity):.2f} m/s, "
            f"limiter {limiter}, endpoint law {endpoint:.2f} m/s")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mouth", required=True, help="X0,Y0,X1,Y1 of the branch's mouth, map frame, m")
    parser.add_argument("--drop", type=float, default=3.0, help="a route this far under the vehicle goes down, m")
    parser.add_argument("runs", nargs="+")
    arguments = parser.parse_args()
    x0, y0, x1, y1 = (float(value) for value in arguments.mouth.split(","))
    for run in arguments.runs:
        directory = Path("log/runs") / run
        ticks = read_track(directory / "mppi" / "mppi_track.jsonl")
        routes = route_geometries(directory / "ros_drone_nav.log")
        entry = next((index for index, tick in enumerate(ticks)
                      if x0 <= tick[1][0] <= x1 and y0 <= tick[1][1] <= y1), None)
        lowest = min(tick[1][2] for tick in ticks)
        if entry is None:
            print(f"{run}: never in the mouth; lowest {lowest:.1f} m")
            continue
        level = ticks[entry][1][2]
        start_time = ticks[entry][0] - 5.0
        first_down = first_back = None
        seen = set()
        lines = []
        for index, tick in enumerate(ticks):
            time_s, place, _velocity, _limiter, _endpoint, generation = tick
            if time_s < start_time or generation in seen or generation not in routes:
                continue
            if first_back is not None or time_s > ticks[entry][0] + 120.0:
                break
            seen.add(generation)
            route = routes[generation]
            route_lowest = min(point[2] for point in route)
            down = route_lowest < level - arguments.drop
            kind = "down" if down else "level"
            lines.append(f"    route {generation} ({kind}, lowest {route_lowest:.1f} m, {len(route)} points, "
                         f"second point ({route[1][0]:.0f}, {route[1][1]:.0f}, {route[1][2]:.0f})): {describe(tick)}")
            if down and first_down is None:
                first_down = index
            if not down and first_down is not None and first_back is None:
                first_back = index
        went_down = lowest < level - 2.0 * arguments.drop
        summary = [f"{run}: in the mouth at {describe(ticks[entry])}; lowest of the flight {lowest:.1f} m "
                   f"({'went down' if went_down else 'stayed on the level'})"]
        if first_down is not None:
            before = [tick for tick in ticks[:first_down + 1] if tick[0] >= ticks[first_down][0] - 10.0]
            bound = sum(1 for tick in before if tick[3] in ("route_endpoint", "goal"))
            summary.append(f"  first route down: {describe(ticks[first_down])}; the endpoint's or the goal's law "
                           f"bound {bound} of {len(before)} ticks of the 10 s before it "
                           f"({100.0 * bound / len(before):.1f} percent)")
        else:
            summary.append("  no route down was made executable")
        under_one = next((tick for tick in ticks[entry:] if tick[1][2] < level - 1.0), None)
        under_three = next((tick for tick in ticks[entry:] if tick[1][2] < level - 3.0), None)
        if under_one is not None and under_three is not None:
            summary.append(f"  from 1 m to 3 m under the mouth's level: {under_three[0] - under_one[0]:.1f} s")
        if first_back is not None:
            deepest = min(tick[1][2] for tick in ticks[first_down:first_back + 1])
            summary.append(f"  first route back on the level: {describe(ticks[first_back])}; "
                           f"{level - deepest:.1f} m under the mouth's level at the deepest before it")
        elif first_down is not None:
            summary.append("  no route back on the level within 120 s of the mouth")
        print("\n".join(summary + lines))


if __name__ == "__main__":
    main()

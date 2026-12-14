#!/usr/bin/env python3
"""route_ends.py LOG...: where the routes to each goal ended (specification K117).

Reads a flight's or a stack replay's ROS log (ros_drone_nav.log, ros_replay.log). For every objective the
planner accepted that had a route activated (a goal commanded again counted once): the distance from the mission goal to the end of the first route
activated for it and of the last one, and the distance the goal's capture latched at. A route "reaches the
mission goal" when it ends anywhere inside the goal tolerance, so the first route may end short of the goal;
the last one says where the vehicle was sent in the end. One line a log: the objectives with a route, how many
first and last routes ended over 0.5 m and over 1.5 m from the goal, the farthest last end, the captures and
how many of them latched over 1.5 m from the goal by the estimate, and how long the first route took to come
after the objective. With --rows, a row for every objective
whose last route ended over 0.5 m from its goal. A point-to-point flight's goal comes from its scenario and no
objective is accepted for it: such a log reads no objective (its capture is the MISSION_GOAL_CAPTURE line).
"""
import math
import re
import sys

OBJECTIVE = re.compile(r"NAVIGATION_OBJECTIVE accepted .*? goal=\(([-\d.]+),([-\d.]+),([-\d.]+)\)")
SUBSTITUTED = re.compile(r"MISSION_WAYPOINT_SEQUENCE substituted goal=\(([-\d.]+),([-\d.]+),([-\d.]+)\)")
GEOMETRY = re.compile(r"\]: ROUTE_GEOMETRY route_generation=(\d+) .*\(([-\d.]+),([-\d.]+),([-\d.]+)\)\s*$")
CAPTURE = re.compile(r"MISSION_GOAL_CAPTURE state=latched .*? distance_m=([\d.]+)")
STAMP = re.compile(r"\[(\d+\.\d+)\]")


def read(path):
    objectives = []
    with open(path, encoding="utf-8", errors="replace") as stream:
        for line in stream:
            if "NAVIGATION_OBJECTIVE accepted" in line or "MISSION_WAYPOINT_SEQUENCE substituted" in line:
                match = OBJECTIVE.search(line) or SUBSTITUTED.search(line)
                if not match:
                    continue
                goal = tuple(float(match.group(index)) for index in (1, 2, 3))
                # The sequence's line repeats the objective's goal to the millimetre, and a goal commanded
                # again is the same goal: its routes are read as one row.
                if objectives and math.dist(objectives[-1]["goal"], goal) < 0.02:
                    continue
                stamp = STAMP.search(line)
                objectives.append({"goal": goal, "ends": [], "capture": None, "wait": None,
                                   "stamp": float(stamp.group(1)) if stamp else 0.0})
            elif "]: ROUTE_GEOMETRY " in line and objectives:
                match = GEOMETRY.search(line)
                if match:
                    end = tuple(float(match.group(index)) for index in (2, 3, 4))
                    objectives[-1]["ends"].append(math.dist(end, objectives[-1]["goal"]))
                    stamp = STAMP.search(line)
                    if objectives[-1]["wait"] is None and stamp:
                        objectives[-1]["wait"] = float(stamp.group(1)) - objectives[-1]["stamp"]
            elif "MISSION_GOAL_CAPTURE state=latched" in line and objectives:
                match = CAPTURE.search(line)
                if match and objectives[-1]["capture"] is None:
                    objectives[-1]["capture"] = float(match.group(1))
    return [objective for objective in objectives if objective["ends"]]


def main():
    rows = "--rows" in sys.argv[1:]
    for path in (argument for argument in sys.argv[1:] if argument != "--rows"):
        routed = read(path)
        first = [objective["ends"][0] for objective in routed]
        last = [objective["ends"][-1] for objective in routed]
        captures = [objective["capture"] for objective in routed if objective["capture"] is not None]
        waits = sorted(objective["wait"] for objective in routed if objective["wait"] is not None)
        print(f"{path}: objectives with a route {len(routed)}; first route ended over 0.5 m "
              f"{sum(end > 0.5 for end in first)}, over 1.5 m {sum(end > 1.5 for end in first)}; last route "
              f"ended over 0.5 m {sum(end > 0.5 for end in last)}, over 1.5 m {sum(end > 1.5 for end in last)}, "
              f"the farthest {max(last, default=0.0):.2f} m; captures {len(captures)}, over 1.5 m "
              f"{sum(capture > 1.5 for capture in captures)}; the first route came after "
              f"{waits[len(waits) // 2] if waits else 0.0:.2f} s at the median, "
              f"{waits[int(len(waits) * 0.95)] if waits else 0.0:.2f} s at the 95th percentile, "
              f"{waits[-1] if waits else 0.0:.2f} s at the most")
        if rows:
            for objective in routed:
                if objective["ends"][-1] > 0.5:
                    goal = ",".join(f"{value:.3f}" for value in objective["goal"])
                    capture = "none" if objective["capture"] is None else f"{objective['capture']:.2f} m"
                    print(f"  {objective['stamp']:.1f} goal ({goal}) routes {len(objective['ends'])} first end "
                          f"{objective['ends'][0]:.2f} m last end {objective['ends'][-1]:.2f} m capture {capture}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""leg_routes.py RUN_DIR...: the short legs of a mission that began on a long way round. For each objective of a
flight (`NAVIGATION_OBJECTIVE accepted` in ros_drone_nav.log) whose straight line from the first route's start to the
goal is at most 4 m, the first route published for it (`PRODUCTION_MPPI_ROUTE3D`: route_start, path_length_m); a leg
is long when that route is over twice the straight line plus a metre. Printed for each run: the legs, the long ones
and the first six as (epoch, straight m, route m). Host, python3 -I."""
import math
import re
import sys

OBJECTIVE = re.compile(r"mission_epoch=(\d+).*goal=\(([-\d.]+),([-\d.]+),([-\d.]+)\)")
ROUTE = re.compile(r"mission_epoch=(\d+).*path_length_m=([-\d.]+).*route_start=\(([-\d.]+),([-\d.]+),([-\d.]+)\)")
SHORT_LEG_M = 4.0


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    for run in sys.argv[1:]:
        goals, first = {}, {}
        with open(f"{run}/ros_drone_nav.log", errors="replace", encoding="utf-8") as log:
            for line in log:
                if "NAVIGATION_OBJECTIVE accepted" in line:
                    if match := OBJECTIVE.search(line):
                        goals[int(match[1])] = tuple(float(match[i]) for i in (2, 3, 4))
                elif "PRODUCTION_MPPI_ROUTE3D" in line:
                    match = ROUTE.search(line)
                    if not match or float(match[2]) <= 0.0:
                        continue
                    epoch = int(match[1])
                    if epoch in goals and epoch not in first:
                        start = tuple(float(match[i]) for i in (3, 4, 5))
                        first[epoch] = (math.dist(start, goals[epoch]), float(match[2]))
        legs = {epoch: leg for epoch, leg in first.items() if leg[0] <= SHORT_LEG_M}
        long_legs = [(epoch, round(straight, 1), round(length, 1))
                     for epoch, (straight, length) in sorted(legs.items()) if length > 2.0 * straight + 1.0]
        print(f"{run}: legs of at most {SHORT_LEG_M:.0f} m {len(legs)}, begun on a route over twice the straight line "
              f"plus 1 m: {len(long_legs)} {long_legs[:6]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

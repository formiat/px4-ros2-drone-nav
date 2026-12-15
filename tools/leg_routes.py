#!/usr/bin/env python3
"""leg_routes.py RUN_DIR...: the short legs of a mission that began on a long way round, and the hover's drift they
were planned at. For each objective of a flight (`NAVIGATION_OBJECTIVE accepted` in ros_drone_nav.log) whose straight
line from the first route's start to the goal is at most 4 m, the first route published for it
(`PRODUCTION_MPPI_ROUTE3D`: route_start, path_length_m, points, eta_s); a leg is long when that route is over twice
the straight line plus a metre, and a direct route is slow when its two points are priced over 10 s. The vehicle's
velocity along the straight line is read from mppi/mppi_track.jsonl at the controller's tick printed last before the
route (`PRODUCTION_MPPI_TICK`, every tenth tick: within 0.2 s). Printed for each run: the legs, the long ones and the
first six as (epoch, straight m, route m), then the long and the slow ones by the drift along the leg (over 0.001 m/s)
or not. Host, python3 -I."""
import bisect
import json
import math
import re
import sys

OBJECTIVE = re.compile(r"mission_epoch=(\d+).*goal=\(([-\d.]+),([-\d.]+),([-\d.]+)\)")
ROUTE = re.compile(r"mission_epoch=(\d+).* points=(\d+) .*path_length_m=([-\d.]+)"
                   r".*route_start=\(([-\d.]+),([-\d.]+),([-\d.]+)\).* eta_s=([-\d.]+)")
TICK = re.compile(r"PRODUCTION_MPPI_TICK tick=(\d+)")
SHORT_LEG_M = 4.0
SLOW_ROUTE_S = 10.0
DRIFT_MPS = 0.001


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    for run in sys.argv[1:]:
        ticks, velocities = [], []
        with open(f"{run}/mppi/mppi_track.jsonl", encoding="utf-8") as track:
            for line in track:
                row = json.loads(line)
                ticks.append(row["tick"])
                velocities.append(row["v"])
        goals, first, tick = {}, {}, 0
        with open(f"{run}/ros_drone_nav.log", errors="replace", encoding="utf-8") as log:
            for line in log:
                if "NAVIGATION_OBJECTIVE accepted" in line:
                    if match := OBJECTIVE.search(line):
                        goals[int(match[1])] = tuple(float(match[i]) for i in (2, 3, 4))
                elif match := TICK.search(line):
                    tick = int(match[1])
                elif "PRODUCTION_MPPI_ROUTE3D" in line:
                    match = ROUTE.search(line)
                    if not match or float(match[3]) <= 0.0:
                        continue
                    epoch = int(match[1])
                    if epoch not in goals or epoch in first:
                        continue
                    start = tuple(float(match[i]) for i in (4, 5, 6))
                    straight = math.dist(start, goals[epoch])
                    velocity = velocities[max(0, bisect.bisect_right(ticks, tick) - 1)]
                    along = (sum(velocity[i] * (goals[epoch][i] - start[i]) for i in range(3)) / straight
                             if straight > 0.0 else 0.0)
                    first[epoch] = (straight, float(match[3]), int(match[2]), float(match[7]), along)
        legs = {epoch: leg for epoch, leg in first.items() if leg[0] <= SHORT_LEG_M}
        long_legs = {epoch for epoch, leg in legs.items() if leg[1] > 2.0 * leg[0] + 1.0}
        slow = {epoch for epoch, leg in legs.items()
                if epoch not in long_legs and leg[2] == 2 and leg[3] > SLOW_ROUTE_S}
        drifting = {epoch for epoch, leg in legs.items() if leg[4] > DRIFT_MPS}
        listed = [(epoch, round(legs[epoch][0], 1), round(legs[epoch][1], 1)) for epoch in sorted(long_legs)]
        print(f"{run}: legs of at most {SHORT_LEG_M:.0f} m {len(legs)}, begun on a route over twice the straight line "
              f"plus 1 m: {len(long_legs)} {listed[:6]}")
        print(f"  planned with a drift along the leg: {len(drifting)} legs, {len(long_legs & drifting)} long, "
              f"{len(slow & drifting)} direct and priced over {SLOW_ROUTE_S:.0f} s; with none or against it: "
              f"{len(legs) - len(drifting)} legs, {len(long_legs - drifting)} long, {len(slow - drifting)} direct and "
              f"priced over {SLOW_ROUTE_S:.0f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())

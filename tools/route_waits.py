#!/usr/bin/env python3
"""The wait for a first route, objective by objective, in a stack's log.

route_waits.py LOG...

LOG is a flight's `ros_drone_nav.log` (or the kept `.gz` of it) or a replay's
`ros_replay.log`. Of every
objective (`mission_epoch`) of the persistent planner: the time from its first
update to the first update with a publishable route, on the log's clock, the
updates before it and the most nodes the feasibility search had explored by
then.
"""

import gzip
import re
import sys


def read(path):
    objectives = {}
    opener = gzip.open if path.endswith(".gz") else open
    with opener(path, "rt", errors="replace") as log:
        for line in log:
            if "PERSISTENT_PLANNER3D stage=complete" not in line:
                continue
            stamp = re.search(r"\[(\d+\.\d+)\]", line)
            epoch = re.search(r"mission_epoch=(\d+)", line)
            if stamp is None or epoch is None:
                continue
            explored = re.search(r"feasibility_explored=(\d+)", line)
            objectives.setdefault(int(epoch.group(1)), []).append(
                (float(stamp.group(1)), " publishable=true" in line,
                 int(explored.group(1)) if explored else 0))
    return objectives


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for path in sys.argv[1:]:
        print(path)
        for epoch, updates in sorted(read(path).items()):
            start = updates[0][0]
            waited = [update for update in updates if not update[1]]
            first = next((update for update in updates if update[1]), None)
            before = waited if first is None else [u for u in waited if u[0] < first[0]]
            wait = "never" if first is None else f"{first[0] - start:.1f} s"
            print(f"  objective {epoch}: updates {len(updates)}, a route after {wait}, "
                  f"{len(before)} updates before it, explored at the most "
                  f"{max((u[2] for u in before), default=0)}")


if __name__ == "__main__":
    main()

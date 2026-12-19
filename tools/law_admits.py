#!/usr/bin/env python3
"""law_admits.py TRACK...: what the speed laws admit over a planner's tick record, a flight's or a replay's.

TRACK is a `mppi_track.jsonl` (`log/runs/RUN/mppi/` for a flight, `log/tools/replay/RUN/stack/mppi/` for the stack
replayed on a flight's bag by `tools/replay_stack.sh`). A replay runs the laws on the recorded motion, so two
builds replayed on one bag are compared on the same flight: what a change of a speed law admits is read before
any flight of it (specification K127). Printed a record, over its planned ticks: the seconds, the mean reference
speed the laws admit, the seconds the curvature law binds and the speed it admits there, and the seconds the
curvature limit stands in each band of half a metre a second, whatever binds. Evaluation only."""
import collections
import json
import sys

BANDS = (0.0, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, float("inf"))


def band(speed):
    return next(index for index in range(len(BANDS) - 1) if BANDS[index] <= speed < BANDS[index + 1])


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for path in sys.argv[1:]:
        ticks = [json.loads(line) for line in open(path)]
        planned = reference = bound = bound_limit = 0.0
        stands = collections.Counter()
        for tick, following in zip(ticks, ticks[1:]):
            step = (following["stamp_ns"] - tick["stamp_ns"]) * 1e-9
            if not 0.0 < step <= 0.5 or tick["planning_state"] != "planned":
                continue
            planned += step
            reference += step * tick["reference_speed_mps"]
            limit = tick["limits"]["curvature"]
            if limit >= 0.0:
                stands[band(limit)] += step
            if tick["limiter"] == "curvature":
                bound += step
                bound_limit += step * limit
        if planned <= 0.0:
            print(f"{path}: no planned tick")
            continue
        bands = " ".join(f"[{BANDS[index]:g}, {BANDS[index + 1]:g}) {stands[index]:.1f}" for index in range(len(BANDS) - 1))
        print(f"{path}: planned {planned:.1f} s, the laws admit {reference / planned:.3f} m/s at the mean; the curvature "
              f"law binds {bound:.1f} s at {bound_limit / max(bound, 1e-9):.2f} m/s; its limit stands, in seconds by "
              f"m/s: {bands}")


if __name__ == "__main__":
    main()

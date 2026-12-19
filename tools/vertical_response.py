#!/usr/bin/env python3
"""vertical_response.py RUN...: the vertical acceleration a flight reached against the one its planner commanded.

Read at the planner's tick record (`log/runs/RUN/mppi/mppi_track.jsonl`) on a grid of 0.05 s, over windows of 0.4 s
at 1.5 m/s or more: the mean of the first control's vertical acceleration over the window, and the vertical
acceleration the vehicle's velocity shows over it. Printed for the windows that commanded 2 m/s^2 or more upward
and for those that commanded as much downward: how many, and the reached acceleration at its weakest twentieth, its
median and its strongest twentieth. A turn up is flown on the thrust above hover and a turn down on less thrust
than hover (specification K125, K127). Evaluation only."""
import json
import math
import sys

import numpy as np

STEP_S, WINDOW = 0.05, 8


def windows(run):
    ticks = [json.loads(line) for line in open(f"log/runs/{run}/mppi/mppi_track.jsonl")]
    stamps = np.array([tick["stamp_ns"] * 1e-9 for tick in ticks])
    grid = np.arange(stamps[0], stamps[-1], STEP_S)
    vertical = np.interp(grid, stamps, [tick["v"][2] for tick in ticks])
    level = np.interp(grid, stamps, [math.hypot(tick["v"][0], tick["v"][1]) for tick in ticks])
    control = np.interp(grid, stamps, [tick["first_control"][2] for tick in ticks])
    reached = (vertical[WINDOW:] - vertical[:-WINDOW]) / (WINDOW * STEP_S)
    commanded = np.convolve(control, np.ones(WINDOW) / WINDOW, mode="valid")[:len(reached)]
    moving = np.hypot(level[:-WINDOW], vertical[:-WINDOW]) >= 1.5
    return reached[moving], commanded[moving]


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    reached, commanded = (np.concatenate(part) for part in zip(*(windows(run) for run in sys.argv[1:])))
    print(f"{len(sys.argv) - 1} flights, {len(reached)} windows of 0.4 s at 1.5 m/s or more")
    for name, chosen, sign in (("up", commanded >= 2.0, 1.0), ("down", commanded <= -2.0, -1.0)):
        got = sign * reached[chosen]
        if len(got) < 20:
            print(f"  commanded {name} by 2 m/s^2 or more: {len(got)} windows")
            continue
        print(f"  commanded {name} by 2 m/s^2 or more: {len(got)} windows, {sign * commanded[chosen].mean():.2f} m/s^2 "
              f"commanded at the mean; reached {np.percentile(got, 5):.2f} m/s^2 at the weakest twentieth, "
              f"{np.median(got):.2f} at the median, {np.percentile(got, 95):.2f} at the strongest twentieth")


if __name__ == "__main__":
    main()

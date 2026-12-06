#!/usr/bin/env python3
"""track_truth.py [--step=S] RUN...: the planner's track of a flight against the truth
(log/runs/RUN/mppi/mppi_track.jsonl against gz_pose.csv, both on the simulation clock). A line a run: the time
between the first tick and the last, the true path flown in it and their ratio, the share of the ticks under
0.3 m/s, and the ticks under the gaze's rule `body` (specification K87: the look at the place of an unseen body or
of a cluster seen to step) with their runs and the longest. With --step=S a line every S seconds before it: the
true place, the estimate's horizontal error with its parts along and across the true motion since the line before
(where the vehicle moved a metre or more), the speed by the estimate, the ground speed and the pitch by the truth
(the speed over the 0.2 s round the tick: a swing of the speed that the estimate does not follow, r4848), the
planning state and the limiter: where along a flight an estimate left the truth and which way (the register's rows on the lidar set's missing loop closure and on the
unaided estimate at the open sky's speed). Host, repository root."""
import bisect
import csv
import json
import math
import sys

step_s = 0.0
runs = []
for argument in sys.argv[1:]:
    if argument.startswith("--step="):
        step_s = float(argument.split("=", 1)[1])
    else:
        runs.append(argument)
if not runs:
    sys.exit(__doc__)
for run in runs:
    try:
        truth = [tuple(float(v) for v in r[:8]) for r in csv.reader(open(f"log/runs/{run}/gz_pose.csv"))
                 if len(r) >= 9]
        ticks = [json.loads(line) for line in open(f"log/runs/{run}/mppi/mppi_track.jsonl")]
    except FileNotFoundError:
        print(run, "no truth or no track")
        continue
    stamps = [row[0] for row in truth]
    path_m = 0.0
    slow = looks = look_runs = longest = current = 0
    previous = line_place = None
    line_s = -math.inf
    for tick in ticks:
        t_s = tick["stamp_ns"] / 1.0e9
        row = truth[min(len(truth) - 1, bisect.bisect_left(stamps, t_s))]
        place = row[1:4]
        if previous is not None:
            path_m += math.dist(place, previous)
        previous = place
        slow += tick["actual_speed_mps"] < 0.3
        if tick["gaze_rule"] == "body":
            looks += 1
            current += 1
            look_runs += current == 1
            longest = max(longest, current)
        else:
            current = 0
        if step_s > 0.0 and t_s - line_s >= step_s:
            ex, ey = tick["p"][0] - place[0], tick["p"][1] - place[1]
            parts = ""
            if line_place is not None:
                dx, dy = place[0] - line_place[0], place[1] - line_place[1]
                moved_m = math.hypot(dx, dy)
                if moved_m >= 1.0:
                    parts = (f" along {(ex * dx + ey * dy) / moved_m:+.2f} across "
                             f"{(ey * dx - ex * dy) / moved_m:+.2f} of {moved_m:.1f} m")
            before = truth[max(0, bisect.bisect_left(stamps, t_s - 0.1) - 1)]
            after = truth[min(len(truth) - 1, bisect.bisect_left(stamps, t_s + 0.1))]
            true_mps = math.dist(after[1:3], before[1:3]) / max(1.0e-9, after[0] - before[0])
            w, qx, qy, qz = row[4:8]
            pitch_deg = math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (w * qy - qz * qx)))))
            print(f"{run} {t_s:7.1f} s truth ({place[0]:.2f}, {place[1]:.2f}, {place[2]:.2f}) error "
                  f"{math.hypot(ex, ey):.2f} m ({ex:+.2f}, {ey:+.2f}){parts} | {tick['actual_speed_mps']:.2f} m/s "
                  f"{tick['planning_state']} {tick['limiter']} | truth {true_mps:.2f} m/s pitch {pitch_deg:+.1f}")
            line_s, line_place = t_s, place
    time_s = (ticks[-1]["stamp_ns"] - ticks[0]["stamp_ns"]) / 1.0e9
    print(f"{run}: {time_s:.0f} s, {path_m:.0f} m, {path_m / max(time_s, 1.0e-9):.2f} m/s | under 0.3 m/s "
          f"{100.0 * slow / len(ticks):.1f} percent of {len(ticks)} ticks | the gaze's rule body on {looks} ticks, "
          f"{look_runs} runs, the longest {longest}")

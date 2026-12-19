#!/usr/bin/env python3
"""speed_budget.py [--table=FILE] [--checks=DIR] [--jobs=N] RUN...: where a flight's time goes, article by article.

The mean flight speed is a path over a time (the mission check's figure: the path of the planner's ticks between
MISSION_READINESS and the successful MISSION_RESULT, over the simulation time between them). The tool gives every
second of that window to exactly one article, read at the planner's tick record (`mppi/mppi_track.jsonl`, stamped
on the simulation clock), so that the articles add up to the flight's time:

- `route_wait`: the wait for the first route of an objective (the windows of `tools/route_waits.py`);
- `no_route`: a tick with no executable route outside those waits;
- `goal_hold`: holding the goal's position, to the mission's result;
- `rest`: a planned tick under 0.25 m/s, by the binding limiter;
- `vertical`: a planned tick at 0.25 m/s or more whose motion is vertical (the vertical speed 0.8 of the speed or
  more: the shafts);
- `crawl`: a planned tick from 0.25 to 1 m/s that is not vertical, by the binding limiter;
- `cruise`: every other planned tick, with its mean speed;
- `untracked`: no tick for more than 0.5 s outside the goal's hold, and the window's ends outside the record.

Printed a flight: the path and the time by the check's rule, the mean, the path by the truth, the seconds of each
article and the limiters of `rest`, of `crawl` and of `cruise` (the last with the mean speed under each). Three
laws are counted where they act: the seconds the curvature law binds a planned tick and the speed it admits there
(K125 lowers it where a turn has a vertical share; `curvature_vertical_s` are those seconds with a vertical speed
of 0.3 m/s or more), the ticks that recaptured their execution input (K124) and the planner's updates whose
feasibility search started over (K123). `--table=FILE` writes the same as tab-separated rows; `--checks=DIR`
reads the mean the mission check printed (`DIR/run_RUN.log`) and puts it beside. `--compare=RUN,RUN,...` reads
the named flights against the others: the mean of each column in both groups, the difference and its standard
error (two independent groups), with the articles also as seconds a hundred metres of path, whose sum is the
inverse of the mean speed. Evaluation only: nothing of it reaches the vehicle."""
from __future__ import annotations

import collections
import csv
import json
import math
import multiprocessing
import os
import re
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(ROOT / "scripts"))
import headless_runtime_evidence as evidence  # noqa: E402
import route_waits  # noqa: E402
import statistics  # noqa: E402

ARTICLES = ("route_wait", "no_route", "goal_hold", "rest", "vertical", "crawl", "cruise", "untracked")
CHECKS = None


def article_of(tick: dict) -> tuple[str, str]:
    state = tick["planning_state"]
    if state == "mission_goal_position_hold":
        return "goal_hold", ""
    if state != "planned":
        return "no_route", ""
    speed = math.hypot(math.hypot(tick["v"][0], tick["v"][1]), tick["v"][2])
    if speed < 0.25:
        return "rest", tick["limiter"]
    if abs(tick["v"][2]) >= 0.8 * speed:
        return "vertical", ""
    if speed < 1.0:
        return "crawl", tick["limiter"]
    return "cruise", ""


def overlap(low: float, high: float, windows: list[tuple[float, float]]) -> float:
    return sum(max(0.0, min(high, end) - max(low, start)) for start, end in windows)


def budget(run: str) -> dict:
    root = ROOT / "log" / "runs" / run
    ros_log = (root / "ros_drone_nav.log").read_text(errors="replace")
    readiness = re.search(evidence.MISSION_READINESS_PATTERN, ros_log)
    result = re.search(evidence.MISSION_SUCCESS_PATTERN, ros_log)
    clock = evidence.simulation_clock_from_truth(root / "gz_pose.csv")
    if readiness is None or result is None or len(clock) < 2:
        return {"run": run, "error": "no readiness, no successful result or no true pose record"}
    started_s, finished_s = float(readiness.group(1)), float(result.group(1))
    begin = evidence.simulation_time_at(clock, started_s)
    end = evidence.simulation_time_at(clock, finished_s)
    # The check's path: the planner's tick positions between the two stamps of the log's clock.
    path_m, previous = 0.0, None
    for tick in re.finditer(evidence.TICK_POSITION_PATTERN, ros_log):
        if not started_s <= float(tick.group(1)) <= finished_s:
            continue
        position = tuple(float(tick.group(index)) for index in (2, 3, 4))
        if not all(math.isfinite(value) for value in position):
            continue
        if previous is not None:
            path_m += math.dist(previous, position)
        previous = position
    truth_m, previous = 0.0, None
    with (root / "gz_pose.csv").open(newline="", encoding="utf-8") as stream:
        for row in csv.reader(stream):
            if len(row) < 9 or not begin <= float(row[0]) <= end:
                continue
            position = (float(row[1]), float(row[2]), float(row[3]))
            if previous is not None:
                truth_m += math.dist(previous, position)
            previous = position
    waits = []
    for updates in route_waits.read(str(root / "ros_drone_nav.log")).values():
        first = next((update for update in updates if update[1]), None)
        waits.append((evidence.simulation_time_at(clock, updates[0][0]),
                      end if first is None else evidence.simulation_time_at(clock, first[0])))
    seconds = collections.Counter()
    metres = collections.Counter()
    limiters = {"rest": collections.Counter(), "crawl": collections.Counter(), "cruise": collections.Counter()}
    cruise_m = collections.Counter()
    curvature_s = curvature_limit = curvature_vertical_s = 0.0
    ticks = [json.loads(line) for line in (root / "mppi" / "mppi_track.jsonl").open()]
    for tick, following in zip(ticks, ticks[1:]):
        low = max(tick["stamp_ns"] * 1e-9, begin)
        high = min(following["stamp_ns"] * 1e-9, end)
        if high <= low:
            continue
        waited = min(high - low, overlap(low, high, waits))
        seconds["route_wait"] += waited
        if (following["stamp_ns"] - tick["stamp_ns"]) * 1e-9 > 0.5:
            # The record stops while the goal is held; any other gap is the planner's own.
            held = tick["planning_state"] == "mission_goal_position_hold"
            seconds["goal_hold" if held else "untracked"] += high - low - waited
            continue
        name, limiter = article_of(tick)
        seconds[name] += high - low - waited
        metres[name] += math.dist(tick["p"], following["p"])
        if name == "cruise":
            limiter = tick["limiter"]
            cruise_m[limiter] += math.dist(tick["p"], following["p"])
        if limiter:
            limiters[name][limiter] += high - low - waited
        if tick["planning_state"] == "planned" and tick["limiter"] == "curvature":
            curvature_s += high - low
            curvature_limit += (high - low) * tick["limits"]["curvature"]
            if abs(tick["v"][2]) >= 0.3:
                curvature_vertical_s += high - low
    # The window's ends outside the record: a wait for a route first, the rest untracked.
    outside = [(begin, min(end, ticks[0]["stamp_ns"] * 1e-9)), (max(begin, ticks[-1]["stamp_ns"] * 1e-9), end)]
    for low, high in outside:
        if high > low:
            waited = min(high - low, overlap(low, high, waits))
            seconds["route_wait"] += waited
            seconds["untracked"] += high - low - waited
    row = {"run": run, "path_m": path_m, "time_s": end - begin, "mean_mps": path_m / (end - begin),
           "truth_path_m": truth_m,
           "cruise_mps": metres["cruise"] / seconds["cruise"] if seconds["cruise"] > 0.0 else 0.0}
    for name in ARTICLES:
        row[name] = seconds[name]
    for name, counter in limiters.items():
        row[f"{name}_by"] = " ".join(
            f"{key}={value:.1f}" + (f"@{cruise_m[key] / value:.2f}" if name == "cruise" and value > 0.0 else "")
            for key, value in counter.most_common())
    row["curvature_s"] = curvature_s
    row["curvature_mps"] = curvature_limit / curvature_s if curvature_s > 0.0 else 0.0
    row["curvature_vertical_s"] = curvature_vertical_s
    row["recaptured"] = row["restarted"] = 0
    for line in ros_log.splitlines():
        recaptured = "PLANNING_TICK" in line and "input_recaptured=true" in line
        restarted = ("PERSISTENT_PLANNER3D stage=complete" in line
                     and re.search(r"feasibility_restarts=[1-9]", line) is not None)
        if not recaptured and not restarted:
            continue
        stamp = re.search(r"\[(\d+\.\d+)\]", line)
        if stamp is not None and started_s <= float(stamp.group(1)) <= finished_s:
            row["recaptured"] += recaptured
            row["restarted"] += restarted
    if CHECKS is not None:
        check = CHECKS / f"run_{run}.log"
        printed = re.search(r"mean flight speed is ([0-9.]+) m/s", check.read_text()) if check.is_file() else None
        row["check_mps"] = float(printed.group(1)) if printed else float("nan")
    return row


def compare(rows: list[dict], named: set[str]) -> None:
    """The named flights against the others, column by column: the two means, the difference, its standard error."""
    for row in rows:
        for name in ARTICLES:
            row[f"{name} s/100m"] = 100.0 * row[name] / row["path_m"]
        row["all s/100m"] = 100.0 * row["time_s"] / row["path_m"]
    after = [row for row in rows if row["run"] in named]
    before = [row for row in rows if row["run"] not in named]
    if len(after) < 2 or len(before) < 2:
        sys.exit("--compare needs two flights or more on each side")
    print(f"SPEED_BUDGET compare: {len(after)} named flights against {len(before)} others")
    for name in [key for key, value in rows[0].items() if isinstance(value, (int, float))]:
        one = [float(row[name]) for row in before]
        two = [float(row[name]) for row in after]
        error = math.sqrt(statistics.variance(one) / len(one) + statistics.variance(two) / len(two))
        difference = statistics.mean(two) - statistics.mean(one)
        ratio = f"{difference / error:+.1f}" if error > 0.0 else "n/a"
        print(f"  {name:22s} others {statistics.mean(one):8.3f}  named {statistics.mean(two):8.3f}  "
              f"difference {difference:+8.3f}  standard error {error:.3f}  ratio {ratio}")


def main() -> None:
    global CHECKS
    runs = [argument for argument in sys.argv[1:] if not argument.startswith("--")]
    options = dict(argument[2:].split("=", 1) for argument in sys.argv[1:] if argument.startswith("--"))
    if not runs:
        sys.exit(__doc__)
    if "checks" in options:
        CHECKS = Path(options["checks"])
    jobs = int(options.get("jobs", max(1, (os.cpu_count() or 3) - 2)))
    print(f"SPEED_BUDGET start {time.strftime('%F %T %z')} flights {len(runs)} jobs {jobs}", flush=True)
    rows = {}
    with multiprocessing.Pool(jobs) as pool:
        for done, row in enumerate(pool.imap_unordered(budget, runs), 1):
            rows[row["run"]] = row
            print(f"SPEED_BUDGET done {done} of {len(runs)} at {time.strftime('%T')}: {row['run']}", flush=True)
    columns = (["run", "path_m", "time_s", "mean_mps"] + (["check_mps"] if CHECKS is not None else [])
               + ["truth_path_m", *ARTICLES, "cruise_mps", "curvature_s", "curvature_mps", "curvature_vertical_s",
                  "recaptured", "restarted", "rest_by", "crawl_by", "cruise_by"])
    lines, read = [], []
    for run in runs:
        row = rows[run]
        if "error" in row:
            print(f"{run}: {row['error']}")
            continue
        lines.append("\t".join(f"{row[name]:.3f}" if isinstance(row[name], float) else str(row[name])
                               for name in columns))
        read.append(row)
        articles = " ".join(f"{name} {row[name]:.1f}" for name in ARTICLES)
        check = f" (the check {row['check_mps']:.3f})" if CHECKS is not None else ""
        print(f"{run}: {row['mean_mps']:.3f} m/s{check}: {row['path_m']:.1f} m in {row['time_s']:.1f} s, by the "
              f"truth {row['truth_path_m']:.1f} m; {articles}; the cruise at {row['cruise_mps']:.2f} m/s; "
              f"rest by {row['rest_by'] or 'none'}; crawl by {row['crawl_by'] or 'none'}; cruise by "
              f"{row['cruise_by'] or 'none'}; the curvature law binds {row['curvature_s']:.1f} s at "
              f"{row['curvature_mps']:.2f} m/s ({row['curvature_vertical_s']:.1f} s with a vertical speed); "
              f"inputs recaptured {row['recaptured']}, searches started over {row['restarted']}")
    if "table" in options:
        Path(options["table"]).write_text("\t".join(columns) + "\n" + "\n".join(lines) + "\n")
    if "compare" in options:
        compare(read, set(options["compare"].split(",")))
    print(f"SPEED_BUDGET end {time.strftime('%F %T %z')}: {len(lines)} of {len(runs)} flights read")


if __name__ == "__main__":
    main()

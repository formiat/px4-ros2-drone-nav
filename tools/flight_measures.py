#!/usr/bin/env python3
"""flight_measures.py RUN...: one Markdown table row a flight with what the measurement of two flights at once
compares (roadmap item 36): the set, free or stepped (`STEP_CONTROLLER`), the core set and the namespaces the flight
was given (`FLIGHT_CPUSET`, `FLIGHT_NAMESPACES`), whether it counts (specification A7 by `host_verdict.py` for a free
flight; for a stepped one the controller's steps, runaways, timeouts and sensor timeouts, `step_controller.csv`), the simulator's
real-time factor at the median, the simulation seconds per wall second over the flight (the mean of the sampler's
factor, or the controller's own speed over its steps), the sampler's largest gap, the age of the poses sent to the
autopilot (95th percentile and the oldest past the estimator's start), the onboard budget (`node_budget.py`: the
tick, the MPPI update, the memory's integration, the estimator; median / 95th percentile, ms), the mean flight speed
and the mission check's failures (`log/tools/run_RUN.log`), and the whole GPU's memory at its peak and load at the
mean (the sampler's one-second `nvidia-smi` reading, so a pair's two flights both show the pair's sum).
Run from the checkout whose `log/` holds the runs."""

from __future__ import annotations

import csv
import json
import re
import statistics
import sys
from pathlib import Path

import numpy as np

import host_verdict
import node_budget

HEADER = ("| run | set | mode | cores | namespaces | counts | factor p50 | sim s per wall s | gap s | pose age p95 / "
          "max ms | tick ms | MPPI ms | memory ms | estimator ms | speed m/s | mission | GPU MiB | GPU % |")
SPEED = re.compile(r"^(?:OK|FAIL): mean flight speed is ([\d.]+) m/s", re.M)


def stepped(run: str) -> tuple[str, float | None]:
    """The step controller's last word on a stepped flight and its simulation seconds per wall second."""
    try:
        rows = list(csv.DictReader(open(f"log/runs/{run}/step_controller.csv")))
    except OSError:
        rows = []
    if not rows:
        return "no: the step controller left no record", None
    last = rows[-1]
    held = last["runaways"] == "0" and last["timeouts"] == "0"
    # Every row is one window of as many steps: the flight's speed is the windows' harmonic mean.
    speeds = [float(row["wall_speed"]) for row in rows if float(row["wall_speed"]) > 0.0]
    word = (f"{'yes' if held else 'no'}: {last['steps']} steps, {last['runaways']} runaways, "
            f"{last['timeouts']} timeouts, {last['sensor_timeouts']} sensor timeouts")
    return word, statistics.harmonic_mean(speeds) if speeds else None


def pair(samples: dict[str, np.ndarray], name: str) -> str:
    if name not in samples:
        return "none"
    return f"{np.percentile(samples[name], 50):.1f} / {np.percentile(samples[name], 95):.1f}"


def row(run: str) -> str:
    manifest = json.load(open(f"log/runs/{run}/manifest.json"))
    overrides = manifest.get("effective_overrides", {})
    profile, median, gap, _, age_p95, age_max = host_verdict.figures(manifest, run)
    records = list(csv.DictReader(open(f"log/runs/{run}/resources.csv")))
    by_stamp = {record["stamp_s"]: record for record in records}.values()

    def column(name: str) -> list[float]:
        values = []
        for record in by_stamp:
            try:
                values.append(float(record[name]))
            except (KeyError, ValueError):
                continue
        return [value for value in values if value == value]

    if overrides.get("STEP_CONTROLLER") == "on":
        mode, (counts, rate) = "stepped", stepped(run)
    else:
        reasons = host_verdict.inspect(run)
        mode, counts = "free", "no: " + "; ".join(reasons) if reasons else "yes"
        factors = column("real_time_factor")
        rate = statistics.fmean(factors) if factors else None
    try:
        samples = node_budget.samples_of(run)
    except OSError:
        samples = {}
    try:
        check = open(f"log/tools/run_{run}.log", errors="ignore").read()
    except OSError:
        check = ""
    speed = SPEED.search(check)
    failures = re.findall(r"^FAIL: (.*)$", check, re.M)
    if not re.search(r"^(OK|FAIL): ", check, re.M):
        mission = "no check"
    elif failures:
        mission = f"{len(failures)} FAIL: {failures[0][:70]}"
    else:
        mission = "ok"
    estimator = "lidar estimator scan_ms" if profile == "lidar" else "camera estimator frame_ms"
    memory, load = column("gpu_memory_used_bytes"), column("gpu_utilization_percent")
    cells = [
        run, "lidar" if profile == "lidar" else "cameras", mode, overrides.get("FLIGHT_CPUSET", "all"),
        overrides.get("FLIGHT_NAMESPACES", "host"), counts,
        "none" if median is None else f"{median:.2f}", "none" if rate is None else f"{rate:.2f}", f"{gap:.1f}",
        f"{age_p95:.0f} / {age_max:.0f}", pair(samples, "planner tick_total_ms"),
        pair(samples, "planner controller_ms"), pair(samples, "memory integration_ms"), pair(samples, estimator),
        speed.group(1) if speed else "none", mission,
        f"{max(memory) / 2**20:.0f}" if memory else "none", f"{statistics.fmean(load):.0f}" if load else "none",
    ]
    return "| " + " | ".join(cells) + " |"


def main() -> int:
    print(HEADER)
    print("|" + " --- |" * (HEADER.count("|") - 1))
    for run in sys.argv[1:]:
        try:
            print(row(run))
        except OSError as error:
            print(f"| {run} | {error} |")
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""series_means.py [GROUP...]: the mean speed of every kept series of a group, one line a series.

A series of five has a spread of its own, and a mean read against the series before it alone says little: the lidar's
Urban mean went from 2.209 to 2.448 m/s between two commits with the same lidar code (r4862 to r4866, r4882 to
r4886). The tool reads every series table the chain wrote (`log/tools/journal/world_series_<commit>.txt`,
`tools/world_series.sh`) and, for each counted flight whose check is still kept (`log/tools/run_RUN.log`, pruned
after a week unless copied), the mean speed, the path and the share of the time held without a route; it prints
the series (one start of the chain) of each group (`urban-lidar` and `urban-cameras` unless named) with three
flights or more, oldest first.
"""
from __future__ import annotations

import re
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
# A slot's line names its counted flight before the colon and, after it, every attempt in order: the voided ones
# first, the counted one last (`tools/world_series.sh`).
COUNTED = re.compile(r"(\S+) \d+ (r\d+): (?:.*;)?\2 VALID")
SPEED = re.compile(r"mean flight speed is ([\d.]+) m/s: ([\d.]+) m in ")
HOLDS = re.compile(r"no-route hold(?:s stay below 3% \(| ratio is )([\d.]+)%")


def main() -> int:
    groups = sys.argv[1:] or ["urban-lidar", "urban-cameras"]
    tables = sorted((ROOT / "log/tools/journal").glob("world_series_*.txt"), key=lambda path: path.stat().st_mtime)
    print(f"SERIES_MEANS start {time.strftime('%F %T %z')} tables {len(tables)} groups {' '.join(groups)}")
    series: dict[tuple[str, int, str], list[tuple[str, float, float, float]]] = {}
    for table in tables:
        commit = table.stem.removeprefix("world_series_")
        started = 0
        for line in table.read_text(errors="replace").splitlines():
            started += line.startswith("SERIES start")
            counted = COUNTED.match(line)
            check = ROOT / f"log/tools/run_{counted.group(2)}.log" if counted else None
            if counted is None or counted.group(1) not in groups or not check.is_file():
                continue
            text = check.read_text(errors="replace")
            speed = SPEED.search(text)
            holds = HOLDS.search(text)
            if speed is not None:
                series.setdefault((commit, started, counted.group(1)), []).append(
                    (counted.group(2), float(speed.group(1)), float(speed.group(2)),
                     float(holds.group(1)) if holds else float("nan")))
    print("| commit | group | flights | mean m/s | least | most | path m | holds % |")
    print("|---|---|---|---|---|---|---|---|")
    printed = 0
    for (commit, _, group), flights in series.items():
        if len(flights) < 3:
            continue
        speeds = [flight[1] for flight in flights]
        print(f"| {commit} | {group} | {flights[0][0]} to {flights[-1][0]}, {len(flights)} | "
              f"{statistics.mean(speeds):.3f} | {min(speeds):.3f} | {max(speeds):.3f} | "
              f"{statistics.mean(flight[2] for flight in flights):.0f} | "
              f"{statistics.mean(flight[3] for flight in flights):.2f} |")
        printed += 1
    print(f"SERIES_MEANS end: {printed} series of {len(series)} with three flights or more")
    return 0


if __name__ == "__main__":
    sys.exit(main())

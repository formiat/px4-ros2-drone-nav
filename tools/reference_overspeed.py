#!/usr/bin/env python3
"""reference_overspeed.py RUN...: how a vehicle keeps to its reference speed (specification K100), per flight and
over all of them, from the controller's records of a flight under `log/runs/RUN/mppi/`.

- Arrivals (`mppi_track.jsonl`, every tick): a tick where the horizontal speed crosses the reference from below after
  gaining 0.4 m/s or more over the 0.3 s before, the reference having stood within 0.1 m/s through that time; the
  overshoot is the most the speed stands over the reference in the 0.6 s after, while the reference stays within
  0.1 m/s. Printed: the count, the overshoot at the median, at p90 and at most.
- Ticks (`mppi_ticks.jsonl`, the logged ticks, some 0.2 s apart): the published ticks with a reference of 0.5 m/s or
  more, those where the measured speed stands 0.5 m/s or more over it, and of those the ones before which the
  reference had fallen by 0.3 m/s or more within the two logged ticks before (a law that bit faster than the
  vehicle brakes) against the ones where it had not.

All the cores but two. Host."""
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor


def arrivals(run):
    rows = []
    try:
        for line in open(f'log/runs/{run}/mppi/mppi_track.jsonl'):
            r = json.loads(line)
            rows.append((r['stamp_ns'] / 1e9, r['reference_speed_mps'], math.hypot(r['v'][0], r['v'][1]),
                         r['planning_state']))
    except FileNotFoundError:
        return []
    out = []
    i = 1
    while i < len(rows):
        t, reference, speed, state = rows[i]
        if state == 'planned' and reference >= 0.8 and rows[i - 1][2] < rows[i - 1][1] and speed >= reference:
            j = i - 1
            stood = True
            while j >= 0 and t - rows[j][0] <= 0.3:
                if abs(rows[j][1] - reference) > 0.1:
                    stood = False
                    break
                j -= 1
            if stood and j >= 0 and speed - rows[j + 1][2] >= 0.4:
                k = i
                most = 0.0
                while k < len(rows) and rows[k][0] - t <= 0.6 and abs(rows[k][1] - reference) <= 0.1:
                    most = max(most, rows[k][2] - reference)
                    k += 1
                out.append(most)
                i = k
                continue
        i += 1
    return out


def ticks(run):
    rows = []
    try:
        for line in open(f'log/runs/{run}/mppi/mppi_ticks.jsonl'):
            r = json.loads(line)
            rows.append((r.get('reference_speed_mps', 0.0), r.get('actual_speed_mps', 0.0),
                         bool(r.get('execution_published'))))
    except FileNotFoundError:
        return 0, 0, 0
    total = fallen = stood = 0
    for i in range(2, len(rows)):
        reference, speed, published = rows[i]
        if not published or reference < 0.5:
            continue
        total += 1
        if speed >= reference + 0.5:
            if max(rows[i - 1][0], rows[i - 2][0]) - reference >= 0.3:
                fallen += 1
            else:
                stood += 1
    return total, fallen, stood


def one(run):
    return run, arrivals(run), ticks(run)


def line(name, overshoots, counted):
    total, fallen, stood = counted
    s = sorted(overshoots) or [0.0]
    return (f'{name}: arrivals at a reference that stood {len(overshoots)}, passed by {s[len(s) // 2]:.2f} m/s at '
            f'the median, {s[min(len(s) - 1, int(0.9 * len(s)))]:.2f} at p90, {s[-1]:.2f} at most; published ticks '
            f'with a reference {total}, 0.5 m/s or more over it {fallen + stood} '
            f'({100.0 * (fallen + stood) / max(total, 1):.1f} %): the reference had fallen {fallen}, had not {stood}')


if __name__ == '__main__':
    runs = sys.argv[1:]
    if not runs:
        sys.exit(__doc__)
    print(f'OVERSPEED start total {len(runs)}', flush=True)
    every = []
    sums = [0, 0, 0]
    with ProcessPoolExecutor(max_workers=max(1, (os.cpu_count() or 4) - 2)) as pool:
        for i, (run, overshoots, counted) in enumerate(pool.map(one, runs), 1):
            print(line(run, overshoots, counted), f'[{i} of {len(runs)}]', flush=True)
            every += overshoots
            sums = [a + b for a, b in zip(sums, counted)]
    print(line('ALL', every, sums))

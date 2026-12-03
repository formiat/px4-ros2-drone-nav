#!/usr/bin/env python3
"""reference_overspeed.py RUN...: how often a vehicle flies faster than its reference speed (specification K100):
per flight and over all of them, from `log/runs/RUN/mppi/mppi_ticks.jsonl` (the logged ticks, some 0.2 s apart), the
published ticks that carry a reference of 0.5 m/s or more, those where the measured speed stands 0.5 m/s or more
over it, and of those the ones before which the reference had not fallen by 0.3 m/s or more within the two logged
ticks before (the vehicle sped past a reference that stood: the seed's own overshoot, K100) against the ones where
it had (a law that bit faster than the vehicle brakes), with the excess of the first kind at the median, p90 and
most. All the cores but two. Host."""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor


def one(run):
    rows = []
    try:
        for line in open(f'log/runs/{run}/mppi/mppi_ticks.jsonl'):
            r = json.loads(line)
            rows.append((r.get('reference_speed_mps', 0.0), r.get('actual_speed_mps', 0.0),
                         bool(r.get('execution_published'))))
    except FileNotFoundError:
        return run, 0, 0, []
    total = fallen = 0
    stood = []
    for i in range(2, len(rows)):
        reference, speed, published = rows[i]
        if not published or reference < 0.5:
            continue
        total += 1
        if speed >= reference + 0.5:
            if max(rows[i - 1][0], rows[i - 2][0]) - reference >= 0.3:
                fallen += 1
            else:
                stood.append(speed - reference)
    return run, total, fallen, stood


def line(name, total, fallen, stood):
    over = fallen + len(stood)
    s = sorted(stood) or [0.0]
    return (f'{name}: published ticks with a reference {total}; 0.5 m/s or more over it {over} '
            f'({100.0 * over / max(total, 1):.1f} %): the reference had fallen {fallen}, had stood {len(stood)} '
            f'(excess {s[len(s) // 2]:.2f} m/s at the median, {s[min(len(s) - 1, int(0.9 * len(s)))]:.2f} at p90, '
            f'{s[-1]:.2f} at most)')


if __name__ == '__main__':
    runs = sys.argv[1:]
    if not runs:
        sys.exit(__doc__)
    print(f'OVERSPEED start total {len(runs)}', flush=True)
    total = fallen = 0
    stood = []
    with ProcessPoolExecutor(max_workers=max(1, (os.cpu_count() or 4) - 2)) as pool:
        for i, (run, t, f, s) in enumerate(pool.map(one, runs), 1):
            print(line(run, t, f, s), f'[{i} of {len(runs)}]', flush=True)
            total += t; fallen += f; stood += s
    print(line('ALL', total, fallen, stood))

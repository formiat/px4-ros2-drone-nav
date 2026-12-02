#!/usr/bin/env python3
"""colliding_heads.py RUN...: how often a planned tick flies the head of a sample that itself meets the memory
(specification K96; the register's rows on the detours and on the clearance ladder): per flight, from
`log/runs/RUN/mppi/mppi_ticks.jsonl`, the planned ticks that carry a control, those whose selected sample is in
collision (`selected_costs.collision`), and of those the ones whose first control accelerates downwards at 2 m/s2
or more. A lidar flight of the Urban base reads 14 to 18 percent; with a detour given to every blocked edge 15 to
30. All the cores but two. Host."""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
def one(run):
    n=c=d=0
    try:
        for line in open(f'log/runs/{run}/mppi/mppi_ticks.jsonl'):
            r=json.loads(line)
            if r.get('execution_mode')!='planned' or not r.get('first_control_available'): continue
            n+=1
            if (r.get('selected_costs') or {}).get('collision'):
                c+=1
                if r['first_control_az_mps2']<=-2.0: d+=1
    except FileNotFoundError:
        return f'{run}: no ticks'
    return f"{run}: planned ticks with a control {n}; selected sample in collision {c} ({100.0*c/max(n,1):.1f} %); of them down at 2 m/s2 or more {d}"
if __name__=='__main__':
    runs=sys.argv[1:]
    print(f'HEADS start total {len(runs)}', flush=True)
    with ProcessPoolExecutor(max_workers=max(1, (os.cpu_count() or 4) - 2)) as ex:
        for i,line in enumerate(ex.map(one, runs),1): print(line, f'[{i} of {len(runs)}]', flush=True)

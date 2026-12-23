#!/usr/bin/env python3
"""inspection_legs.py --box=X0,Y0,Z0,X1,Y1,Z1 RUN...: every viewpoint leg of an object's inspection by the truth
(roadmap item 47; specification K134): how far from the object's box (the truth's, map frame) each viewpoint was
planned, how near the vehicle came on the leg to it (base_link 0.24 m over the model's origin), and the advance
past the viewpoint (the planned distance less the nearest flown). A leg is the second goal the mission node sends
after an INSPECTION_VIEWPOINT line (the approach is the first), to the frame or the next viewpoint. A line a run
(log/runs/RUN: ros_drone_nav.log, gz_pose.csv), then all the legs together."""
import re, csv, bisect, sys
import numpy as np
box = [a for a in sys.argv[1:] if a.startswith("--box=")]
if len(box) != 1: sys.exit(__doc__)
corners = [float(v) for v in box[0][6:].split(",")]
lo, hi = np.array(corners[:3]), np.array(corners[3:])
runs = [a for a in sys.argv[1:] if not a.startswith("--")]
def to_box(p): return float(np.linalg.norm(np.maximum(np.maximum(lo - p, p - hi), 0.0)))
allrows = []
for run in runs:
    log = open(f"log/runs/{run}/ros_drone_nav.log", errors="replace").read()
    pose = [[float(v) for v in row[:9]] for row in csv.reader(open(f"log/runs/{run}/gz_pose.csv"))]
    wall = sorted((p[8], p[0]) for p in pose); ts = [p[0] for p in pose]
    P = np.array([[p[1], p[2], p[3] + 0.24] for p in pose])
    def clock(w):
        i = min(max(bisect.bisect_left(wall, (w, -1e18)), 1), len(wall) - 1); (w0, c0), (w1, c1) = wall[i - 1], wall[i]
        return c0 if w1 <= w0 else c0 + (w - w0) / (w1 - w0) * (c1 - c0)
    events = [(clock(float(m.group(1))), m.group(2)) for m in re.finditer(
        r"\[(\d+\.\d+)\] \[survey_mission_node\]: (INSPECTION_VIEWPOINT(?:_AGAIN)? [^\n]*|INSPECTION_FRAME [^\n]*|SURVEY_COMMAND sent='goal[^\n]*)", log)]
    view = None; rows = []
    for k, (t, text) in enumerate(events):
        m = re.match(r"INSPECTION_VIEWPOINT(_AGAIN)? index=(\d+) .*?position=\(([-\d.,]+)\)", text)
        if m:
            view = (np.array([float(v) for v in m.group(3).split(",")]), bool(m.group(1))); sent = 0; continue
        if text.startswith("SURVEY_COMMAND") and view is not None:
            sent += 1
            if sent == 2:  # the leg to the viewpoint itself
                end = next((e[0] for e in events[k + 1:] if e[1].startswith(("INSPECTION_FRAME", "INSPECTION_VIEWPOINT"))), t + 30.0)
                i, j = bisect.bisect_left(ts, t), bisect.bisect_left(ts, end)
                if j > i + 2:
                    d = np.array([to_box(p) for p in P[i:j]])
                    rows.append((run, view[1], to_box(view[0]), d.min(), d[-1]))
    r = np.array([[x[2], x[3], x[4]] for x in rows]); allrows += rows
    adv = r[:, 0] - r[:, 1]
    print(f"{run}: {len(r)} legs; the viewpoint from the object: least {r[:,0].min():.2f} p5 {np.percentile(r[:,0],5):.2f} m; the nearest on a leg {r[:,1].min():.2f} m; "
          f"the advance past the viewpoint: p50 {np.median(adv):+.2f} p95 {np.percentile(adv,95):+.2f} most {adv.max():+.2f} m; legs within 1.0 m: {(r[:,1]<1.0).sum()}")
r = np.array([[x[2], x[3], x[4]] for x in allrows]); adv = r[:, 0] - r[:, 1]
print(f"all: {len(r)} legs; advance p50 {np.median(adv):+.2f} p95 {np.percentile(adv,95):+.2f} p99 {np.percentile(adv,99):+.2f} most {adv.max():+.2f}; "
      f"of the {int((r[:,1]<1.0).sum())} legs that came within 1.0 m the viewpoint stood {np.sort(r[r[:,1]<1.0,0]).round(2).tolist()} m off and the advance was {np.sort(adv[r[:,1]<1.0]).round(2).tolist()}")

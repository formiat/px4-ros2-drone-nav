#!/usr/bin/env python3
"""safety_filter_need.py [--table FILE] [--jobs N] RUN...: what a safety filter between the horizon and the command
would have had to correct in the kept flights (roadmap item 44; the owner's rule of 2026-12-18: the filter is built
only if this measurement, made offline, shows what it would have corrected).

A filter of the control-barrier kind keeps the vehicle where it can still stop before the nearest surface. The
measurement gives it the best field it could have, the world's truth voxelization, and asks of every airborne
moment of a flight, by the true pose (gz_pose.csv):

    barrier = clearance - closing * latency - closing^2 / (2 * deceleration)

`clearance` is the true body's distance to the nearest occupied voxel (body_truth_clearance.py's cylinder),
`closing` the true velocity's component toward that voxel, `latency` the 0.10 s the speed laws charge
(speed_reaction_latency_s) and `deceleration` what the vehicle is guaranteed: 1.4 m/s^2 when the surface is over or
under the body (guaranteed_vertical_stopping_deceleration_mps2), the profile's horizontal acceleration beside it (4
on the stereo set, 5 on the lidar). A moment with a negative barrier is one in which the vehicle could no longer
stop short of that surface by braking alone: there, and only there, such a filter has something to correct. A filter
that reads the memory and not the truth can do no more than this one.

A row a flight: the airborne seconds judged, the seconds under the barrier and their runs, the worst moment (the
barrier, the clearance, the closing speed, where and when), whether the flight ended in a contact (the crash
node's line, `cause=physical_collision`: the simulator's own contact, not the truth grid's, in which a wall stands up
to a voxel nearer than in the world) and how long before it the barrier was negative without a break; whether the
flight counts by its host (host_verdict.py, A7). A contact is told apart by what the stack was doing in the half
minute before it: under the failsafe ladder (the supervisor's or the offboard's rung, K90, K104) or in a landing by
dead reckoning the vehicle descends onto whatever is under it, which is what those rungs are, and no filter of the
distance field has anything to correct there; a contact "in flight" is one a plan was being flown into.

The truth is the upper bound of any field. What the filter that would be built reads is the memory, so for every
contact in flight the planner's own record of its last second and a half is read too (mppi/mppi_track.jsonl): the
body's clearance to the memory's evidence at the first constrained sample of the motion under execution and the
path to it (`constrained_clearance_m`, `distance_to_constraint_m`), the least clearance of the horizon chosen
(`minimum_esdf_m`), the speed limiter and the planner's state. A surface the memory held within a metre of path of
the vehicle is one a filter of the memory's field had before it; where the record shows no constraint at all, the
memory did not hold what the vehicle touched, and no such filter would have seen it. The truth grid is the world's of refused_stops.py (0.25 m in the
caves, 0.5 m over the open sky), so the barrier errs toward "needed". The summary goes to stdout, the table to --table; the batch logs its
start, its total and every fifty flights done. Evaluation only."""
from __future__ import annotations

import argparse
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

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import host_verdict  # noqa: E402
import refused_stops  # noqa: E402

LATENCY_S = 0.10
VERTICAL_DECELERATION = 1.4
HORIZONTAL_DECELERATION = {"cameras": 4.0, "lidar": 5.0}
SAMPLE_S = 0.2
STAMP = re.compile(r"\[(\d{9,}\.\d+)\]")
# What the log says of a vehicle that is being landed and not flown: the ladder's rung with its cause, the landing
# by dead reckoning, the landing reported.
LANDING = re.compile(r"rung=[1-4] cause=\w+|DEAD_RECKONING_LANDING|VEHICLE_LANDED|MISSION_LANDED")
MAXIMUM_REACH_M = 6.0
RADIUS, BELOW, ABOVE, CENTRE = refused_stops.RADIUS, refused_stops.BELOW, refused_stops.ABOVE, refused_stops.CENTRE


def nearest(occupancy, x: float, y: float, z: float, reach: float) -> tuple[float, tuple[float, float, float]]:
    """The body's least distance to an occupied voxel within `reach`, and the unit vector from the body to it."""
    bounds = occupancy.bounds
    res = bounds.resolution_m
    best, toward = reach, (0.0, 0.0, 0.0)
    i0 = math.floor((x - RADIUS - reach - bounds.origin_x_m) / res)
    i1 = math.floor((x + RADIUS + reach - bounds.origin_x_m) / res)
    j0 = math.floor((y - RADIUS - reach - bounds.origin_y_m) / res)
    j1 = math.floor((y + RADIUS + reach - bounds.origin_y_m) / res)
    k0 = math.floor((z - BELOW - reach - bounds.origin_z_m) / res)
    k1 = math.floor((z + ABOVE + reach - bounds.origin_z_m) / res)
    for i in range(i0, i1 + 1):
        lo_x = bounds.origin_x_m + i * res
        dx = min(max(x, lo_x), lo_x + res) - x
        for j in range(j0, j1 + 1):
            lo_y = bounds.origin_y_m + j * res
            dy = min(max(y, lo_y), lo_y + res) - y
            planar = math.hypot(dx, dy)
            radial = max(0.0, planar - RADIUS)
            if radial >= best:
                continue
            for k in range(k0, k1 + 1):
                lo_z = bounds.origin_z_m + k * res
                dz = max(lo_z - (z + ABOVE), 0.0) - max((z - BELOW) - (lo_z + res), 0.0)
                distance = math.hypot(radial, dz)
                if distance < best and refused_stops.occupied(occupancy, i, j, k):
                    best = distance
                    scale = radial / planar if planar > 0.0 else 0.0
                    norm = math.hypot(dx * scale, dy * scale, dz)
                    toward = (dx * scale / norm, dy * scale / norm, dz / norm) if norm > 0.0 else (0.0, 0.0, 0.0)
    return best, toward


def memory_before(directory: Path, contact: float) -> dict:
    """What the planner's record says the memory held on the executed motion in the 1.5 s before the contact."""
    ticks = []
    try:
        with open(directory / "mppi" / "mppi_track.jsonl") as track:
            for line in track:
                # A cheap reject before the parse: the stamp is the record's second field.
                try:
                    stamp = int(line.split('"stamp_ns":', 1)[1].split(",", 1)[0]) * 1e-9
                except (IndexError, ValueError):
                    continue
                if contact - 1.5 <= stamp <= contact + 0.05:
                    ticks.append(json.loads(line))
    except OSError:
        return {"ticks": 0}
    def least(name: str) -> float:
        values = [t[name] for t in ticks if isinstance(t.get(name), (int, float)) and t[name] >= 0.0]
        return min(values, default=math.nan)
    near = [t for t in ticks if isinstance(t.get("constrained_clearance_m"), (int, float))
            and t["constrained_clearance_m"] >= 0.0 and 0.0 <= t.get("distance_to_constraint_m", -1.0) <= 1.0]
    return {"ticks": len(ticks), "held": len(near), "clearance": least("constrained_clearance_m"),
            "path": least("distance_to_constraint_m"), "horizon": least("minimum_esdf_m"),
            "limiters": sorted({str(t.get("limiter")) for t in ticks}),
            "states": sorted({f"{t.get('planning_state')}/{t.get('execution_reason')}" for t in ticks})}


def read_run(run: str) -> dict:
    directory = Path("log/runs") / run
    try:
        manifest = json.load(open(directory / "manifest.json"))
    except (OSError, ValueError):
        return {"run": run, "skipped": "no manifest"}
    overrides = manifest.get("effective_overrides", {})
    parts = manifest.get("world", {}).get("path", "").split("/")
    world = parts[3] if len(parts) > 3 else "/".join(parts)
    sensor_set = "lidar" if overrides.get("NAVIGATION_SENSOR_PROFILE") == "lidar" else "cameras"
    occupancy, offset = refused_stops.grid(world)
    if occupancy is None:
        return {"run": run, "skipped": f"no truth grid of {world}"}
    truth = []
    try:
        for row in csv.reader(open(directory / "gz_pose.csv")):
            if len(row) >= 9:
                truth.append((float(row[0]), float(row[1]), float(row[2]), float(row[3]), float(row[8])))
    except (OSError, ValueError):
        return {"run": run, "skipped": "no truth"}
    if len(truth) < 100:
        return {"run": run, "skipped": "no truth"}
    try:
        counted = not host_verdict.inspect(run)
    except (OSError, ValueError, KeyError, StopIteration):
        counted = None
    crash_wall = None
    landing: list[tuple[float, str]] = []
    try:
        for line in open(directory / "ros_drone_nav.log", errors="replace"):
            stamp = STAMP.search(line)
            if stamp is None:
                continue
            if "cause=physical_collision" in line:
                crash_wall = float(stamp.group(1))
                break
            if (marker := LANDING.search(line)) and "rung=0" not in marker.group(0):
                landing.append((float(stamp.group(1)), marker.group(0)))
    except OSError:
        pass
    landed_by = sorted({marker for stamp, marker in landing if crash_wall is not None and crash_wall - stamp <= 30.0})
    # Airborne: from a metre over the start to the contact, or in a flight without one to the last moment the
    # vehicle is farther than 3 m from where it ends (a landing's clearance is zero and answers for no flight).
    start_z, end = truth[0][3], truth[-1]
    first = next((n for n, row in enumerate(truth) if row[3] > start_z + 1.0), None)
    if crash_wall is not None:
        last = next((n for n in range(len(truth) - 1, -1, -1) if truth[n][4] <= crash_wall), None)
    else:
        last = next((n for n in range(len(truth) - 1, -1, -1) if math.dist(truth[n][1:4], end[1:4]) > 3.0), None)
    if first is None or last is None or last <= first:
        return {"run": run, "skipped": "never airborne"}
    horizontal = HORIZONTAL_DECELERATION[sensor_set]
    samples = []
    next_t = truth[first][0]
    for n in range(first, last + 1):
        t, x, y, z, _ = truth[n]
        if t < next_t and n != last:
            continue
        next_t = t + SAMPLE_S
        before = truth[max(first, n - 5)]
        after = truth[min(last, n + 5)]
        span = after[0] - before[0]
        if span <= 0.0:
            continue
        velocity = tuple((after[axis] - before[axis]) / span for axis in (1, 2, 3))
        speed = math.hypot(*velocity)
        reach = min(MAXIMUM_REACH_M, 0.3 + speed * LATENCY_S + speed * speed / (2.0 * VERTICAL_DECELERATION))
        distance, toward = nearest(occupancy, x + offset[0], y + offset[1], z + offset[2] + CENTRE, reach)
        if distance >= reach:
            # Nothing within what the vehicle needs to stop at this speed toward anything: no barrier is crossed
            # (but where the reach was capped, which is counted).
            samples.append((t, distance, 0.0, math.inf if reach < MAXIMUM_REACH_M else math.nan, (x, y, z)))
            continue
        closing = max(0.0, sum(velocity[axis] * toward[axis] for axis in range(3)))
        deceleration = VERTICAL_DECELERATION if abs(toward[2]) > 0.5 else horizontal
        barrier = distance - closing * LATENCY_S - closing * closing / (2.0 * deceleration)
        samples.append((t, distance, closing, barrier, (x, y, z)))
    judged = [s for s in samples if not math.isnan(s[3])]
    under = [s for s in judged if s[3] < 0.0]
    runs_under, previous = 0, None
    for sample in under:
        if previous is None or sample[0] - previous > 2.5 * SAMPLE_S:
            runs_under += 1
        previous = sample[0]
    contact = truth[last][0] if crash_wall is not None else None
    warning = math.nan
    if contact is not None:
        # How long before the contact the barrier was negative without a break (a sample already at the surface
        # has no closing speed left to read and breaks nothing).
        warning = 0.0
        for sample in reversed(judged):
            if sample[3] >= 0.0 and sample[1] > 0.05:
                break
            if sample[3] < 0.0:
                warning = contact - sample[0]
    worst = min(judged, key=lambda s: s[3]) if judged else None
    return {"run": run, "world": world + ("+body" if "MOVING_BODIES" in overrides else ""), "set": sensor_set,
            "counted": counted, "airborne_s": len(samples) * SAMPLE_S, "judged_s": len(judged) * SAMPLE_S,
            "capped_s": (len(samples) - len(judged)) * SAMPLE_S, "under_s": len(under) * SAMPLE_S,
            "runs_under": runs_under, "worst": worst, "contact": contact, "landed_by": landed_by,
            "approach": [(s[0] - contact, s[1], s[2], s[3]) for s in judged[-11:]] if contact is not None else [],
            "memory": memory_before(directory, contact) if contact is not None and not landed_by else {},
            "warning_s": warning, "least_clearance": min((s[1] for s in judged), default=math.nan)}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", nargs="+")
    parser.add_argument("--table", type=Path, help="the tab-separated table, a row a flight")
    parser.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 4) - 2))
    args = parser.parse_args()
    print(f"SAFETY_FILTER_NEED start {time.strftime('%F %T %z')} total {len(args.runs)}", file=sys.stderr, flush=True)
    results = []
    with multiprocessing.Pool(max(1, min(args.jobs, len(args.runs)))) as pool:
        for count, result in enumerate(pool.imap_unordered(read_run, args.runs, chunksize=2), 1):
            results.append(result)
            if count % 50 == 0 or count == len(args.runs):
                print(f"SAFETY_FILTER_NEED done {count} of {len(args.runs)} at {time.strftime('%T')}",
                      file=sys.stderr, flush=True)
    results.sort(key=lambda r: int(r["run"].lstrip("r")) if r["run"].lstrip("r").isdigit() else 0)
    flights = [r for r in results if "skipped" not in r]
    skipped = collections.Counter(r["skipped"].split(" of ")[0] for r in results if "skipped" in r)
    label = {True: "counted", False: "void", None: "verdict unknown"}
    if args.table:
        with open(args.table, "w") as out:
            out.write("run\tworld\tset\tcounted\tairborne_s\tjudged_s\tunder_s\truns_under\tworst_barrier_m\t"
                      "worst_clearance_m\tworst_closing_mps\tworst_t_s\tworst_x\tworst_y\tworst_z\tleast_clearance_m\t"
                      "contact_t_s\twarning_s\tlanded_by\n")
            for f in flights:
                w = f["worst"]
                c = f["contact"]
                out.write(f"{f['run']}\t{f['world']}\t{f['set']}\t{f['counted']}\t{f['airborne_s']:.1f}\t"
                          f"{f['judged_s']:.1f}\t{f['under_s']:.1f}\t{f['runs_under']}\t{w[3]:.3f}\t{w[1]:.3f}\t"
                          f"{w[2]:.3f}\t{w[0]:.1f}\t{w[4][0]:.1f}\t{w[4][1]:.1f}\t{w[4][2]:.1f}\t"
                          f"{f['least_clearance']:.3f}\t{c if c is not None else math.nan:.1f}\t"
                          f"{f['warning_s']:.1f}\t{'; '.join(f['landed_by'])}\n")
    print(f"Flights judged {len(flights)} of {len(results)}; left out: "
          + (", ".join(f"{reason} {count}" for reason, count in skipped.most_common()) or "none") + ".")
    print("\nBy world, set and the host's verdict: flights, airborne hours judged, flights with a moment under the "
          "barrier, seconds under it, contacts:")
    groups: dict[tuple[str, str, str], list[dict]] = collections.defaultdict(list)
    for f in flights:
        groups[(f["world"], f["set"], label[f["counted"]])].append(f)
    for key in sorted(groups):
        members = groups[key]
        print(f"  {key[0]:38s} {key[1]:8s} {key[2]:16s} flights {len(members):4d}  "
              f"{sum(m['judged_s'] for m in members) / 3600.0:6.2f} h  under {sum(m['under_s'] > 0 for m in members):4d}  "
              f"{sum(m['under_s'] for m in members):7.1f} s  contacts {sum(m['contact'] is not None for m in members):3d}")
    counted = [f for f in flights if f["counted"] is True]
    no_contact = [f for f in counted if f["contact"] is None]
    print("\nThe three answers, over the flights that count:")
    print(f"  1. Without a contact: {len(no_contact)} flights, {sum(f['judged_s'] for f in no_contact) / 3600.0:.2f} h; "
          f"under the barrier in {sum(f['under_s'] > 0 for f in no_contact)} of them, "
          f"{sum(f['under_s'] for f in no_contact):.1f} s in {sum(f['runs_under'] for f in no_contact)} runs "
          "(the vehicle stopped or turned short of the surface each time: a filter would have braked a motion that "
          "ended without a contact).")
    contacts = [f for f in counted if f["contact"] is not None]
    landings = [f for f in contacts if f["landed_by"]]
    flown = [f for f in contacts if not f["landed_by"]]
    warned = [f for f in flown if f["warning_s"] > 0.0]
    print(f"  2. With a contact: {len(contacts)} flights. Under the failsafe ladder or in a landing by dead reckoning: "
          f"{len(landings)} (a descent onto what is under the vehicle; nothing for such a filter to correct). In "
          f"flight: {len(flown)}; the barrier was negative before the contact in {len(warned)} of them, for "
          + (", ".join(f"{f['run']} {f['warning_s']:.1f} s" for f in warned) or "none") + ".")
    for f in flown:
        print(f"     {f['run']} ({f['world']}, {f['set']}), the last two seconds, t to the contact / clearance / "
              "closing / barrier: "
              + "; ".join(f"{dt:+.1f} s {d:.2f} m {c:.2f} m/s {b:+.2f}" for dt, d, c, b in f["approach"]))
        m = f["memory"]
        if m.get("ticks"):
            print(f"       the memory in the last 1.5 s ({m['ticks']} ticks): a surface within a metre of path on "
                  f"the executed motion in {m['held']} ticks, its least body clearance {m['clearance']:.2f} m at "
                  f"{m['path']:.2f} m of path; the chosen horizon's least clearance {m['horizon']:.2f} m; limiters "
                  f"{', '.join(m['limiters'])}; states {', '.join(m['states'])}")
        else:
            print("       the memory in the last 1.5 s: no record of the planner's ticks")
    held = [f for f in flown if f["memory"].get("held")]
    print(f"     The memory held a surface within a metre of path on the executed motion before the contact in "
          f"{len(held)} of {len(flown)} ({', '.join(f['run'] for f in held) or 'none'}); in the others the record "
          "shows none, or there is no record.")
    print(f"  3. Not judged (the reach capped at {MAXIMUM_REACH_M:.0f} m at speed): "
          f"{sum(f['capped_s'] for f in counted):.1f} s of {sum(f['airborne_s'] for f in counted):.1f} s.")
    print("\nThe twenty deepest moments under the barrier (flights that count, no contact):")
    for f in sorted(no_contact, key=lambda f: f["worst"][3])[:20]:
        w = f["worst"]
        print(f"  {f['run']:6s} {f['world'][:30]:30s} {f['set']:8s} barrier {w[3]:+.2f} m, clearance {w[1]:.2f} m, "
              f"closing {w[2]:.2f} m/s at {w[0]:.1f} s ({w[4][0]:.1f}, {w[4][1]:.1f}, {w[4][2]:.1f}); "
              f"under {f['under_s']:.1f} s in {f['runs_under']} runs; least clearance {f['least_clearance']:.2f} m")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""injection_outcome.py RUN...: what became of a vehicle after an injected failure of an onboard process.

Roadmap item 44, the flight supervisor's injection matrix: a flight whose pilot stops or kills one process of
the stack (`PILOT_EVENTS` `fault:stop:NODE@T`, `fault:kill:NODE@T`). For each run it reads the pilot's record
(`pilot.csv`: the injection, the autopilot's modes, the disarm), the truth (`gz_pose.csv`: the speed at the
injection, the way and the descent after it, the touchdown, the attitude at the end), the stack's log (the
ladder's and the autopilot contract's events, the contact detector) and the autopilot's (its failsafe), and
prints the events in order and one line of the outcome.

A flight with a safety area that the vehicle left (specification K131, `SAFETY_AREA_BOUNDS_M`) is read the same way,
the exit in the injection's place: when the autopilot's position (the planner's track, in the map's frame) first
stood outside the box, how long after it the supervisor declared each rung for the area, how far beyond the boundary
the true vehicle came (where its brake ended and at the most to the record's end), and the braking path of the speed it crossed at by the stack's own stopping law
(`drone_city_nav/config/urban_mvp.yaml`: the latency its speed laws charge, `speed_reaction_latency_s` and
`reference_tracking_lag_s`, and the hold's deceleration), with the time the declaration took.
"""
from __future__ import annotations

import bisect
import csv
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
NAV_STATES = {0: "MANUAL", 1: "ALTCTL", 2: "POSCTL", 3: "AUTO_MISSION", 4: "AUTO_LOITER", 5: "AUTO_RTL",
              12: "DESCEND", 13: "TERMINATION", 14: "OFFBOARD", 17: "AUTO_TAKEOFF", 18: "AUTO_LAND"}
# The ladder's lines before the supervisor (r4922 to r4931) were PLANNER_HEALTH's.
STACK_EVENTS = re.compile(r"(PLANNER_HEALTH lost=\S+ action=\S+|FAILSAFE_LADDER rung=\d(?: reason=\S+)?|"
                          r"FLIGHT_SUPERVISOR (?:rung=\d cause=\S+|command=\S+ cause=\S+)|"
                          r"EMERGENCY_LANDING started=\S+ reason=\S+|"
                          r"DEAD_RECKONING_\w+ \S+|AUTOPILOT_CONTROL state=\S+(?: reason=\S+)?|POSITION_LOST \S+|"
                          r"VEHICLE_DESTROYED role=\S+ .*?obstacle_collision='[^']*'|MISSION_LANDED disarmed=\S+|"
                          r"OPERATOR_COMMAND accepted=\S+ command='[^']*'|process has died[^\n]*|"
                          r"shutting down[^\n]*|GCS_LINK \S+|RC_LINK \S+)")


def tilt_deg(qx: float, qy: float) -> float:
    # The angle between the body's vertical and the world's.
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))))


def beyond(box: list[float], point: list[float]) -> float:
    """How far outside the box the point stands, on the axis it stands out the most; nought and less inside."""
    return max(max(box[axis] - point[axis], point[axis] - box[axis + 3]) for axis in range(3))


def area_exit(directory: Path) -> float | None:
    """The simulation clock at which the vehicle left its safety area by the autopilot's position, with the exit's
    own lines printed; none where the flight had no area or stayed inside it."""
    bounds = json.load(open(directory / "manifest.json"))["effective_overrides"].get("SAFETY_AREA_BOUNDS_M")
    if not bounds:
        return None
    box = [float(value) for value in bounds.split(",")]
    crossed = None
    with open(directory / "mppi/mppi_track.jsonl") as track:
        inside = None
        for line in track:
            row = json.loads(line)
            if beyond(box, row["p"]) > 0.0:
                crossed = (row["stamp_ns"] * 1.0e-9, row["p"], inside)
                break
            inside = row["stamp_ns"] * 1.0e-9
    if crossed is None:
        print(f"the safety area {bounds} was not left by the autopilot's position")
        return None
    at, position, inside = crossed
    print(f"- area {bounds}: the autopilot's position outside at {at:.2f} at ({position[0]:.2f}, {position[1]:.2f}, "
          f"{position[2]:.2f}), {beyond(box, position):.2f} m beyond"
          + ("" if inside is None else f"; inside {at - inside:.2f} s before"))
    # The truth: clock, x, y, z, the quaternion, the wall's stamp, by which the log's lines are placed on the clock.
    truth = sorted([float(value) for value in row] for row in csv.reader(open(directory / "gz_pose.csv")) if len(row) >= 9)
    wall = sorted((sample[8], sample[0]) for sample in truth)

    def clock_at(wall_s: float) -> float:
        index = min(max(bisect.bisect_left(wall, (wall_s, -math.inf)), 1), len(wall) - 1)
        (wall_before, clock_before), (wall_after, clock_after) = wall[index - 1], wall[index]
        if wall_after <= wall_before:
            return clock_before
        return clock_before + (wall_s - wall_before) / (wall_after - wall_before) * (clock_after - clock_before)

    log = (directory / "ros_drone_nav.log").read_text(errors="replace")
    declared = None
    for found in re.finditer(r"\[(\d+\.\d+)\] \[flight_supervisor\]: FLIGHT_SUPERVISOR (rung=\d cause=\S+(?: \S+=\S+)?)", log):
        clock = clock_at(float(found.group(1)))
        if clock >= at - 1.0:
            print(f"- supervisor {clock:.2f} ({clock - at:+.2f} s): {found.group(2)}")
            if declared is None and "cause=area" in found.group(2):
                declared = clock
    after = [sample for sample in truth if sample[0] >= at]
    here = next((sample for sample in reversed(truth) if sample[0] <= at), truth[0])
    # The speed at the exit over a tenth of a second: a vehicle that leaves accelerating is slower over any longer.
    back = next((sample for sample in reversed(truth) if sample[0] <= at - 0.05), truth[0])
    ahead = next((sample for sample in truth if sample[0] >= at + 0.05), truth[-1])
    speed = math.dist(ahead[1:4], back[1:4]) / max(ahead[0] - back[0], 1e-6)
    farthest = max(after, key=lambda sample: beyond(box, sample[1:4]))
    # Where the brake ended: the first sample a tenth of a second on from which the vehicle moved under 0.02 m.
    stopped = next((first for first, second in zip(after, after[5:]) if math.dist(first[1:4], second[1:4]) < 0.02),
                   after[-1])
    hold = (ROOT / "drone_city_nav/config/urban_mvp.yaml").read_text()
    deceleration = float(re.search(r"unavailable_path_braking_acceleration_mps2: ([\d.]+)", hold).group(1))
    latency = sum(float(re.search(name + r": ([\d.]+)", hold).group(1))
                  for name in ("speed_reaction_latency_s", "reference_tracking_lag_s"))
    delay = max((declared if declared is not None else at) - at, 0.0)
    path = speed * (delay + latency) + speed * speed / (2.0 * deceleration)
    print(f"- truth beyond the boundary: {beyond(box, here[1:4]):+.2f} m at the exit at {speed:.2f} m/s, "
          f"{beyond(box, stopped[1:4]):.2f} m where the brake ended at {stopped[0]:.2f}, at the most "
          f"{beyond(box, farthest[1:4]):.2f} m at {farthest[0]:.2f}; the braking path of that speed {path:.2f} m "
          f"({delay:.2f} s to the declaration, {latency:.2f} s of the laws' latency, {deceleration:.1f} m/s^2; "
          f"{speed * speed / (2.0 * deceleration):.2f} m without a latency)")
    return at


def outcome(run: str) -> None:
    directory = ROOT / "log/runs" / run
    pilot = list(csv.DictReader(open(directory / "pilot.csv")))
    faults = [row for row in pilot if row["vehicle"] == "fault"]
    print(f"## {run}")
    at = float(faults[0]["clock_s"]) if faults else area_exit(directory)
    if at is None:
        print("no injection in the pilot's record and no exit from a safety area")
        return
    for row in pilot:
        if float(row["clock_s"]) >= at:
            detail = row["detail"]
            if row["what"] == "nav_state":
                detail = NAV_STATES.get(int(detail), detail)
            print(f"- pilot {float(row['clock_s']):.2f} (+{float(row['clock_s']) - at:.2f} s): {row['what']} {detail}")
    # The truth: clock, x, y, z, the quaternion (w, x, y, z).
    pose = [[float(value) for value in row[:8]] for row in csv.reader(open(directory / "gz_pose.csv"))]
    after = [sample for sample in pose if sample[0] >= at - 1.0]

    def speed(index: int, span_s: float = 0.4) -> tuple[float, float]:
        here = after[index]
        back = next((s for s in reversed(after[:index]) if here[0] - s[0] >= span_s), after[0])
        dt = max(here[0] - back[0], 1e-6)
        return math.hypot(here[1] - back[1], here[2] - back[2]) / dt, (here[3] - back[3]) / dt

    start = next(index for index, sample in enumerate(after) if sample[0] >= at)
    plane, vertical = speed(start)
    print(f"- truth at the injection ({after[start][0]:.2f}): ({after[start][1]:.1f}, {after[start][2]:.1f}, "
          f"{after[start][3]:.2f}), {plane:.2f} m/s in the plane, {vertical:+.2f} m/s vertical")
    way = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(after[start:], after[start + 1:]))
    last = after[-1]
    # The touchdown: the first moment after which the height stays within 5 cm to the record's end.
    rest = len(after) - 1
    while rest > start and abs(after[rest - 1][3] - last[3]) < 0.05:
        rest -= 1
    fastest_plane = max(speed(index)[0] for index in range(start, len(after)))
    fastest_down = min(speed(index)[1] for index in range(start, len(after)))
    print(f"- truth after: {way:.1f} m flown in the plane, {after[start][3] - last[3]:+.2f} m of height lost, at most "
          f"{fastest_plane:.2f} m/s in the plane and {fastest_down:+.2f} m/s vertical")
    if rest > start and last[0] - after[rest][0] > 1.0:
        index = max(start, rest - 1)
        while index > start and after[rest][0] - after[index][0] < 0.3:
            index -= 1
        touch_plane, touch_vertical = speed(index)
        print(f"- at rest from {after[rest][0]:.2f} (+{after[rest][0] - at:.2f} s) at height {last[3]:.2f}; arriving at "
              f"{touch_vertical:+.2f} m/s vertical, {touch_plane:.2f} m/s in the plane; tilt at the end "
              f"{tilt_deg(last[5], last[6]):.1f} deg")
    else:
        end_plane, end_vertical = speed(len(after) - 1)
        print(f"- not at rest at the record's end ({last[0]:.2f}, +{last[0] - at:.2f} s): height {last[3]:.2f}, "
              f"{end_plane:.2f} m/s in the plane, {end_vertical:+.2f} m/s vertical, tilt "
              f"{tilt_deg(last[5], last[6]):.1f} deg")
    log = (directory / "ros_drone_nav.log").read_text(errors="replace")
    seen: dict[str, int] = {}
    for match in STACK_EVENTS.finditer(log[log.find("armed in offboard") if "armed in offboard" in log else 0:]):
        seen[match.group(1)] = seen.get(match.group(1), 0) + 1
    for event, count in seen.items():
        print(f"- stack: {event}" + (f" (x{count})" if count > 1 else ""))
    autopilot = (directory / "px4_drone_nav.log").read_text(errors="replace")
    for line in autopilot.splitlines():
        if re.search(r"\[(failsafe|commander|navigator)\]", line) and not re.search(r"Ready for takeoff|Armed by|Takeoff|Arming denied|LED:", line):
            print(f"- autopilot: {line.strip()}")
    check = ROOT / f"log/tools/run_{run}.log"
    if check.is_file():
        for line in check.read_text(errors="replace").splitlines():
            if line.startswith(("FAIL: crash", "OK: no crash", "VOID", "FAIL: no vehicle", "OK: no vehicle collided")):
                print(f"- check: {line}")


def main() -> int:
    for run in sys.argv[1:]:
        outcome(run)
    return 0


if __name__ == "__main__":
    sys.exit(main())

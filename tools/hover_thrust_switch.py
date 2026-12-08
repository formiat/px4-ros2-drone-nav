#!/usr/bin/env python3
"""hover_thrust_switch.py RUN_DIR|ULOG...: what PX4's change of hover thrust leaves in the vertical velocity
integrator after a takeoff (specification K106), from PX4's own log of a flight (a run's directory names its log in
`px4_drone_nav.log`; the logs are kept some days).

The position controller starts on `MPC_THR_HOVER` and takes the hover thrust estimator's value when that turns
valid, two seconds into the flight. It keeps the thrust of that moment by moving the difference into the integrator
(`PositionControl::updateHoverThrust`), computed from the whole acceleration setpoint of that moment: what of the
setpoint is a transient (a feed-forward, a velocity error) leaves a quarter of itself, at a change of 0.60 to 0.80,
as a charge the integrator then loses at `MPC_Z_VEL_I_ACC` times the velocity error only. One line a flight:

- the hover thrust the controller used before the estimate and after it (its thrust over 1 + a/g);
- when the first planned setpoint (one with an acceleration) came, relative to the change;
- the integrator's charge before the change and in the 1.2 s after it, up positive: the controller's acceleration
  setpoint less the feed-forward and less `MPC_Z_VEL_P_ACC` times the velocity error, on the controller's samples
  that follow a logged trajectory setpoint within 30 ms (the log keeps every tenth);
- the height at the change, the height lost in the 4 s after it and the fastest descent there.

Host (pyulog); the flights are read on all cores but two."""
import multiprocessing
import os
import re
import sys
import time

import numpy as np
from pyulog import ULog

G = 9.80665
TOPICS = ["vehicle_local_position", "vehicle_local_position_setpoint", "trajectory_setpoint",
          "hover_thrust_estimate"]


def ulog_of(argument):
    """The log a run's directory names, or the argument itself."""
    if not os.path.isdir(argument):
        return argument, os.path.basename(argument)
    with open(os.path.join(argument, "px4_drone_nav.log"), errors="replace") as px4_log:
        match = re.search(r"Opened full log file: \./(log/\S+\.ulg)", px4_log.read())
    if match is None:
        return None, os.path.basename(argument)
    return (os.path.join("external/PX4-Autopilot/build/px4_sitl_default/rootfs/0", match.group(1)),
            os.path.basename(os.path.normpath(argument)))


def charge(rows, low, high):
    values = [value for stamp, value in rows if low <= stamp <= high]
    return float(np.median(values)) if values else float("nan")


def read(argument):
    path, name = ulog_of(argument)
    if path is None or not os.path.exists(path):
        return f"{name} no log"
    try:
        log = ULog(path, TOPICS)
    except Exception as error:  # a log cut short by the simulator's end
        return f"{name} unreadable ({type(error).__name__})"
    data = {entry.name: entry.data for entry in log.data_list if entry.multi_id == 0}
    if any(topic not in data for topic in TOPICS):
        return f"{name} no flight"
    position, setpoint, asked, estimate = (data[topic] for topic in TOPICS)
    valid = np.flatnonzero(estimate["valid"] > 0)
    if len(valid) == 0:
        return f"{name} the estimate never valid"
    change = int(estimate["timestamp"][valid[0]])
    gain = float(log.initial_parameters.get("MPC_Z_VEL_P_ACC", 4.0))
    thrust_up = -setpoint["thrust[2]"]
    asked_up = -setpoint["acceleration[2]"]
    with np.errstate(divide="ignore", invalid="ignore"):
        hover = thrust_up / (1.0 + asked_up / G)
    stamps = setpoint["timestamp"]

    def hover_between(low, high):
        chosen = hover[(stamps >= low) & (stamps <= high) & np.isfinite(hover)]
        return float(np.median(chosen)) if len(chosen) else float("nan")

    charges = []
    for index, stamp in enumerate(asked["timestamp"]):
        row = int(np.searchsorted(stamps, stamp, side="left"))
        if row >= len(stamps) or stamps[row] - stamp > 30000:
            continue
        state = max(int(np.searchsorted(position["timestamp"], stamps[row], side="right")) - 1, 0)
        feed_forward = -float(asked["acceleration[2]"][index])
        if not np.isfinite(feed_forward):
            feed_forward = 0.0
        error = -float(setpoint["vz"][row]) + float(position["vz"][state])
        value = float(asked_up[row]) - feed_forward - gain * error
        if np.isfinite(value):
            charges.append((int(stamps[row]), value))
    # The takeoff's setpoints name a height alone; the first with an acceleration after them is the plan's.
    takeoff = np.flatnonzero(~np.isfinite(asked["acceleration[2]"]) &
                             (asked["timestamp"] < change + 4_000_000))
    plan = float("nan")
    if len(takeoff) and takeoff[-1] + 1 < len(asked["timestamp"]):
        plan = (int(asked["timestamp"][takeoff[-1] + 1]) - change) * 1e-6
    after = (position["timestamp"] >= change) & (position["timestamp"] <= change + 4_000_000)
    if not after.any():
        return f"{name} the flight ends at the change"
    height = -position["z"][after]
    return (f"{name} hover {hover_between(change - 1_000_000, change - 150_000):.2f} -> "
            f"{hover_between(change + 200_000, change + 1_200_000):.2f} plan {plan:+.2f} s "
            f"charge {charge(charges, change - 1_500_000, change - 100_000):+.2f} -> "
            f"{charge(charges, change + 100_000, change + 1_200_000):+.2f} m/s2 "
            f"height {height[0]:.2f} lost {height[0] - float(height.min()):.2f} "
            f"descent {float(position['vz'][after].max()):.2f}")


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    arguments = sys.argv[1:]
    workers = max(1, (os.cpu_count() or 4) - 2)
    print(f"# start {time.strftime('%H:%M:%S')} total {len(arguments)} workers {workers}", file=sys.stderr)
    with multiprocessing.Pool(workers) as pool:
        for done, line in enumerate(pool.imap(read, arguments), start=1):
            print(line, flush=True)
            if done % 50 == 0 or done == len(arguments):
                print(f"# {time.strftime('%H:%M:%S')} done {done} of {len(arguments)}", file=sys.stderr)


if __name__ == "__main__":
    main()

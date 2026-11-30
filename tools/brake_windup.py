#!/usr/bin/env python3
"""brake_windup.py ULOG...: what the offboard's local brake leaves in the autopilot's velocity integrator
(specification K98), from PX4's own log of a flight (`external/PX4-Autopilot/build/px4_sitl_default/rootfs/0/log/
<date>/<time>.ulg`, kept some days). A brake is a run of trajectory setpoints with a finite horizontal acceleration
and either a horizontal velocity of exactly zero over a fixed position (the brake until 2026-11-30) or no horizontal
position (the brake since). For each one entered at 2 m/s or more: the speed it was entered at, the acceleration
the autopilot's position controller asked for at its most (its own setpoint, `vehicle_local_position_setpoint`),
how far the vehicle went before it stood (under 0.2 m/s), and the part of the controller's acceleration setpoint
that neither the velocity error nor the feed-forward explains, along the direction of travel, over the half second
after it stood: the velocity integrator's charge (positive: onward, towards whatever the brake was for), with the
distance a position hold lets such a charge carry the vehicle, charge / (MPC_XY_VEL_P_ACC * MPC_XY_P). Host
(pyulog)."""
import sys

import numpy as np
from pyulog import ULog

TOPICS = ["vehicle_local_position", "vehicle_local_position_setpoint", "trajectory_setpoint"]


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    charges = []
    for path in sys.argv[1:]:
        log = ULog(path, TOPICS)
        data = {entry.name: entry.data for entry in log.data_list}
        if any(topic not in data for topic in TOPICS):
            print(f"{path}: no offboard flight"); continue
        gain_v = log.initial_parameters.get("MPC_XY_VEL_P_ACC", 1.8)
        gain_p = log.initial_parameters.get("MPC_XY_P", 0.95)
        local, control, asked = (data[topic] for topic in TOPICS)
        t_local, t_control, t_asked = (table["timestamp"] / 1e6 for table in (local, control, asked))
        feed = np.stack([asked["acceleration[0]"], asked["acceleration[1]"]], axis=1)
        velocity_asked = np.stack([asked["velocity[0]"], asked["velocity[1]"]], axis=1)
        braking = np.isfinite(feed).all(axis=1) & (
            (np.isfinite(asked["position[0]"]) & (velocity_asked == 0.0).all(axis=1))
            | ~np.isfinite(asked["position[0]"]) & np.isfinite(velocity_asked).all(axis=1)
            & (np.hypot(*velocity_asked.T) < 0.999 * np.interp(
                t_asked, t_local, np.hypot(local["vx"], local["vy"]))))
        edges = np.flatnonzero(np.diff(np.concatenate([[0], braking.astype(int), [0]])))
        for start, end in zip(edges[::2], edges[1::2]):
            if t_asked[min(end, len(t_asked) - 1)] - t_asked[start] < 0.1:
                continue
            i = min(np.searchsorted(t_local, t_asked[start]), len(t_local) - 1)
            velocity = np.array([local["vx"][i], local["vy"][i]])
            speed = float(np.hypot(*velocity))
            if speed < 2.0:
                continue
            onward = velocity / speed
            standing = np.flatnonzero((t_local > t_local[i]) & (np.hypot(local["vx"], local["vy"]) < 0.2))
            if not len(standing) or t_local[standing[0]] - t_local[i] > 3.0:
                continue
            stood = standing[0]
            went = float((np.array([local["x"][stood], local["y"][stood]])
                          - np.array([local["x"][i], local["y"][i]])) @ onward)
            during = (t_control >= t_asked[start]) & (t_control <= t_local[stood])
            most = float(np.hypot(control["acceleration[0]"][during], control["acceleration[1]"][during]).max()) \
                if during.any() else float("nan")
            samples = []
            for at in np.arange(t_local[stood], t_local[stood] + 0.5, 0.05):
                c = min(np.searchsorted(t_control, at), len(t_control) - 1)
                p = min(np.searchsorted(t_local, at), len(t_local) - 1)
                a = min(np.searchsorted(t_asked, at, side="right") - 1, len(t_asked) - 1)
                setpoint = np.array([control["acceleration[0]"][c], control["acceleration[1]"][c]])
                error = np.array([control["vx"][c] - local["vx"][p], control["vy"][c] - local["vy"][p]])
                forward = np.nan_to_num(feed[a])
                if np.isfinite(setpoint).all() and np.isfinite(error).all():
                    samples.append(float((setpoint - gain_v * error - forward) @ onward))
            if not samples:
                continue
            charge = float(np.median(samples))
            charges.append(charge)
            print(f"{path.split('/')[-1]}: a brake at {t_asked[start]:.1f} s from {speed:.2f} m/s; the controller asked "
                  f"{most:.1f} m/s2 at most; stood after {went:.2f} m; the integrator's charge onward {charge:+.2f} m/s2 "
                  f"(a hold lets it carry {charge / (gain_v * gain_p):+.2f} m)")
    if charges:
        print(f"{len(charges)} brakes from 2 m/s or more: the charge onward {np.median(charges):+.2f} m/s2 at the median, "
              f"{min(charges):+.2f} to {max(charges):+.2f}; over +0.3 m/s2 in {sum(c > 0.3 for c in charges)}")


if __name__ == "__main__":
    main()

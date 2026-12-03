#!/usr/bin/env python3
"""brake_windup.py ULOG...: what the offboard's local brake asks of the autopilot and what follows it
(specification K98), from PX4's own log of a flight (`external/PX4-Autopilot/build/px4_sitl_default/rootfs/0/log/
<date>/<time>.ulg`, kept some days). A brake is a run of trajectory setpoints with a finite horizontal acceleration
and either a horizontal velocity of exactly zero over a fixed position (the brake until 2026-11-30) or no horizontal
position and a velocity under the vehicle's own (the brake since). For each one entered at 2 m/s or more:

- the speed it was entered at, the vertical speed there (positive down), and the acceleration the autopilot's
  position controller asked for at its most (its own setpoint, `vehicle_local_position_setpoint`): what the
  airframe cannot give, PX4's anti-windup puts into the velocity integrator along the motion;
- how long the thrust setpoint stood at its limit while the vehicle braked (`vehicle_thrust_setpoint`, a norm of
  0.99 or more): a brake that also had a height to hold against a descent spent its thrust there (r4498);
- how far the vehicle went before it stood (under 0.2 m/s) and the mean deceleration that is, v^2 / 2d;
- the height it lost and gained while it braked (the autopilot's own height): the brake holds no height, and with no
  height named the autopilot read the vertical velocity asked against the derivative of its altitude (r4689). A
  brake that did not stand within 3 s is listed with its heights alone;
- where it went in the second after it stood, along its direction of travel: the farthest onward and the farthest
  back (a new horizon may move it too: the brake's own share is what a still position hold shows);
- when a position hold with a still target follows for half a second: the part of the controller's acceleration
  setpoint that neither the velocity error nor the feed-forward explains, along the direction of travel — the
  velocity integrator's charge (positive: onward, towards whatever the brake was for), with the distance such a
  hold lets it carry the vehicle, charge / (MPC_XY_VEL_P_ACC * MPC_XY_P).

Host (pyulog)."""
import sys

import numpy as np
from pyulog import ULog

TOPICS = ["vehicle_local_position", "vehicle_local_position_setpoint", "trajectory_setpoint"]
THRUST = "vehicle_thrust_setpoint"


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    asked_most, decelerations, onward_most, back_most, charges, saturated, sunk = [], [], [], [], [], [], []
    for path in sys.argv[1:]:
        log = ULog(path, [*TOPICS, THRUST])
        data = {entry.name: entry.data for entry in log.data_list}
        if any(topic not in data for topic in TOPICS):
            continue
        gain_v = log.initial_parameters.get("MPC_XY_VEL_P_ACC", 1.8)
        gain_p = log.initial_parameters.get("MPC_XY_P", 0.95)
        local, control, asked = (data[topic] for topic in TOPICS)
        thrust = data.get(THRUST)
        t_local, t_control, t_asked = (table["timestamp"] / 1e6 for table in (local, control, asked))
        place = np.stack([local["x"], local["y"]], axis=1)
        speed_all = np.hypot(local["vx"], local["vy"])
        feed = np.stack([asked["acceleration[0]"], asked["acceleration[1]"]], axis=1)
        velocity_asked = np.stack([asked["velocity[0]"], asked["velocity[1]"]], axis=1)
        position_asked = np.stack([asked["position[0]"], asked["position[1]"]], axis=1)
        pinned = np.isfinite(position_asked).all(axis=1)
        braking = np.isfinite(feed).all(axis=1) & (
            (pinned & (velocity_asked == 0.0).all(axis=1))
            | (~pinned & np.isfinite(velocity_asked).all(axis=1)
               & (np.hypot(*velocity_asked.T) < 0.999 * np.interp(t_asked, t_local, speed_all))))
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
            standing = np.flatnonzero((t_local > t_local[i]) & (speed_all < 0.2))
            if not len(standing) or t_local[standing[0]] - t_local[i] > 3.0:
                last = min(np.searchsorted(t_local, t_asked[min(end, len(t_asked) - 1)]), len(t_local) - 1)
                fall = local["z"][i:last + 1] - local["z"][i]
                sunk.append(float(fall.max()))
                print(f"{path.split('/')[-1]}: a brake at {t_asked[start]:.1f} s from {speed:.2f} m/s, {local['vz'][i]:+.2f} "
                      f"m/s down, not at rest within 3 s: {t_local[last] - t_local[i]:.1f} s of braking, the height lost "
                      f"{fall.max():.2f} m and gained {max(0.0, -fall.min()):.2f} m at the most")
                continue
            stood = standing[0]
            fall = local["z"][i:stood + 1] - local["z"][i]
            sunk.append(float(fall.max()))
            went = float((place[stood] - place[i]) @ onward)
            during = (t_control >= t_asked[start]) & (t_control <= t_local[stood])
            if not during.any() or went <= 0.05:
                continue
            most = float(np.hypot(control["acceleration[0]"][during], control["acceleration[1]"][during]).max())
            later = min(np.searchsorted(t_local, t_local[stood] + 1.0), len(t_local) - 1)
            along = (place[stood:later + 1] - place[stood]) @ onward
            at_limit = 0.0
            if thrust is not None:
                t_thrust = thrust["timestamp"] / 1e6
                braked = (t_thrust >= t_asked[start]) & (t_thrust <= t_local[stood])
                norm = np.sqrt(thrust["xyz[0]"] ** 2 + thrust["xyz[1]"] ** 2 + thrust["xyz[2]"] ** 2)
                if braked.sum() > 1:
                    at_limit = float((norm[braked] >= 0.99).mean() * (t_local[stood] - t_asked[start]))
            saturated.append(at_limit)
            text = (f"{path.split('/')[-1]}: a brake at {t_asked[start]:.1f} s from {speed:.2f} m/s, {local['vz'][i]:+.2f} m/s "
                    f"down; asked {most:.1f} m/s2 at most; the thrust at its limit {at_limit:.2f} s; stood after {went:.2f} m "
                    f"({speed * speed / (2.0 * went):.1f} m/s2), the height lost {fall.max():.2f} m and gained {max(0.0, -fall.min()):.2f} m; "
                    f"in the next second {along.max():+.2f} m onward and {along.min():+.2f} m back at the farthest")
            asked_most.append(most); decelerations.append(speed * speed / (2.0 * went))
            onward_most.append(float(along.max())); back_most.append(float(along.min()))
            # A still position hold through the half second after it stood: the integrator shows.
            window = (t_asked >= t_local[stood]) & (t_asked <= t_local[stood] + 0.5)
            if window.sum() >= 5 and pinned[window].all() and not np.isfinite(velocity_asked[window]).any() \
                    and np.ptp(position_asked[window], axis=0).max() < 1.0e-3:
                samples = []
                for at in np.arange(t_local[stood] + 0.1, t_local[stood] + 0.5, 0.05):
                    c = min(np.searchsorted(t_control, at), len(t_control) - 1)
                    p = min(np.searchsorted(t_local, at), len(t_local) - 1)
                    setpoint = np.array([control["acceleration[0]"][c], control["acceleration[1]"][c]])
                    error = np.array([control["vx"][c] - local["vx"][p], control["vy"][c] - local["vy"][p]])
                    if np.isfinite(setpoint).all() and np.isfinite(error).all():
                        samples.append(float((setpoint - gain_v * error) @ onward))
                if samples:
                    charge = float(np.median(samples))
                    charges.append(charge)
                    text += (f"; under the still hold that followed the integrator's charge onward {charge:+.2f} m/s2 "
                             f"(carries {charge / (gain_v * gain_p):+.2f} m)")
            print(text)
    if asked_most:
        print(f"{len(asked_most)} brakes from 2 m/s or more: asked {np.median(asked_most):.1f} m/s2 at the median "
              f"({min(asked_most):.1f} to {max(asked_most):.1f}); mean deceleration {np.median(decelerations):.1f} m/s2 at "
              f"the median ({min(decelerations):.1f} to {max(decelerations):.1f}); in the second after standing the "
              f"farthest onward {np.median(onward_most):+.2f} m at the median ({max(onward_most):+.2f} at most), the "
              f"farthest back {np.median(back_most):+.2f} m ({min(back_most):+.2f} at most); the thrust at its limit in "
              f"{sum(1 for value in saturated if value >= 0.1)} of them for 0.1 s or more ({max(saturated):.2f} s at most)")
    if sunk:
        print(f"{len(sunk)} brakes with those that did not stand: the height lost {np.median(sunk):.2f} m at the median, "
              f"{max(sunk):.2f} m at the most")
    if charges:
        print(f"{len(charges)} of them followed by a still position hold: the integrator's charge onward "
              f"{np.median(charges):+.2f} m/s2 at the median, {min(charges):+.2f} to {max(charges):+.2f}")


if __name__ == "__main__":
    main()

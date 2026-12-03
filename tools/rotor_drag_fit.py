#!/usr/bin/env python3
"""rotor_drag_fit.py [--step S] [--reckon K[,K...]] ULG...: the rotors' drag as the stereo estimator reads it
(specification K21, K101), from PX4's own log of a flight
(external/PX4-Autopilot/build/px4_sitl_default/rootfs/0/log/<date>/<time>.ulg, with the simulator's truth topics):
the accelerometer's mean reading across the rotor axis over a step (0.133 s, the estimator's frame period over the
open sky, unless given) against the true body velocity there. Printed a flight and over all of them, by band of
the speed across the axis: the samples, the coefficient (the least squares through the origin, 1/s) and the
residual of an axis (root mean square, m/s^2). With --reckon, dead reckoning on the drag alone for each coefficient
given: the reading over the coefficient as the velocity across the axis (the truth's attitude, the truth's velocity
along the axis), integrated over windows of 30 s that begin every 5 s and cover 150 m or more, against the truth's
displacement; the error as a share of the path, its median, 95th percentile and most. Host (pyulog).

  python3 tools/rotor_drag_fit.py --reckon 0.118,0.109 external/PX4-Autopilot/build/px4_sitl_default/rootfs/0/log/2026-12-03/06_51_13.ulg
"""
from __future__ import annotations

import sys

import numpy as np
from pyulog import ULog

BANDS_MPS = ((0.5, 2.0), (2.0, 4.0), (4.0, 6.0), (6.0, 9.0), (9.0, 12.0), (12.0, 14.0), (14.0, 17.0))
WINDOW_S = 30.0
WINDOW_EVERY_S = 5.0
WINDOW_PATH_M = 150.0


def rotation(q: np.ndarray) -> np.ndarray:
    """The body's axes in the local frame, from the attitude quaternion (w, x, y, z)."""
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def flight(path: str, step: float) -> dict[str, np.ndarray]:
    """The step means of a flight: the reading across the axis, the true body velocity, position and attitude."""
    log = ULog(path)
    position = log.get_dataset("vehicle_local_position_groundtruth").data
    attitude = log.get_dataset("vehicle_attitude_groundtruth").data
    combined = log.get_dataset("sensor_combined").data
    stamps = combined["timestamp"] * 1.0e-6
    bins = np.floor((stamps - stamps[0]) / step).astype(int)
    count = np.maximum(np.bincount(bins), 1)
    reading = np.stack([np.bincount(bins, combined[f"accelerometer_m_s2[{axis}]"]) / count for axis in (0, 1)], 1)
    middle = stamps[0] + (np.arange(len(count)) + 0.5) * step
    at = position["timestamp"] * 1.0e-6
    velocity = np.stack([np.interp(middle, at, position[name]) for name in ("vx", "vy", "vz")], 1)
    place = np.stack([np.interp(middle, at, position[name]) for name in ("x", "y")], 1)
    at = attitude["timestamp"] * 1.0e-6
    q = np.stack([np.interp(middle, at, attitude[f"q[{index}]"]) for index in range(4)], 1)
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    axes = np.stack([rotation(row) for row in q])
    body_velocity = np.einsum("nji,nj->ni", axes, velocity)
    return {"reading": reading, "body_velocity": body_velocity, "place": place, "axes": axes}


def bands(reading: np.ndarray, body_velocity: np.ndarray) -> list[str]:
    lines = []
    speed = np.linalg.norm(body_velocity[:, :2], axis=1)
    for low, high in BANDS_MPS:
        pick = (speed >= low) & (speed < high)
        if pick.sum() < 30:
            continue
        across, read = -body_velocity[pick, :2], reading[pick]
        coefficient = float((across * read).sum() / (across * across).sum())
        residual = float(np.sqrt(((read - coefficient * across) ** 2).mean()))
        lines.append(f"  {low:4.1f} to {high:4.1f} m/s: {int(pick.sum()):5d} samples, {coefficient:.4f} 1/s, "
                     f"residual {residual:.3f} m/s^2 an axis")
    return lines


def reckoning(data: dict[str, np.ndarray], coefficient: float, step: float) -> list[float]:
    """The share of the path (percent) each window's dead reckoning on the drag alone ends off by."""
    body = data["body_velocity"].copy()
    body[:, :2] = -data["reading"] / coefficient
    local = np.einsum("nij,nj->ni", data["axes"], body)[:, :2]
    width, every = int(WINDOW_S / step), int(WINDOW_EVERY_S / step)
    shares = []
    for first in range(0, len(local) - width, every):
        place = data["place"][first:first + width + 1]
        path = float(np.linalg.norm(np.diff(place, axis=0), axis=1).sum())
        if path < WINDOW_PATH_M:
            continue
        error = np.linalg.norm(local[first:first + width].sum(0) * step - (place[-1] - place[0]))
        shares.append(100.0 * float(error) / path)
    return shares


def main() -> int:
    arguments = sys.argv[1:]
    step, coefficients = 0.133, []
    while arguments and arguments[0] in ("--step", "--reckon"):
        if arguments[0] == "--step":
            step = float(arguments[1])
        else:
            coefficients = [float(value) for value in arguments[1].split(",")]
        arguments = arguments[2:]
    if not arguments:
        print(__doc__)
        return 2
    flights = []
    shares: dict[float, list[float]] = {coefficient: [] for coefficient in coefficients}
    for path in arguments:
        data = flight(path, step)
        flights.append(data)
        print(f"{path.rsplit('/', 1)[-1]}: {len(data['reading'])} steps of {step} s")
        print("\n".join(bands(data["reading"], data["body_velocity"])))
        for coefficient in coefficients:
            own = reckoning(data, coefficient, step)
            shares[coefficient] += own
            if own:
                print(f"  reckoned on {coefficient} 1/s: {len(own)} windows, {np.median(own):.2f} percent of the "
                      f"path at the median, {np.percentile(own, 95):.2f} at the 95th percentile, {max(own):.2f} at the most")
    if len(flights) > 1:
        print(f"all {len(flights)} flights:")
        print("\n".join(bands(np.concatenate([data["reading"] for data in flights]),
                              np.concatenate([data["body_velocity"] for data in flights]))))
        for coefficient, every in shares.items():
            if every:
                print(f"  reckoned on {coefficient} 1/s: {len(every)} windows, {np.median(every):.2f} percent of the "
                      f"path at the median, {np.percentile(every, 95):.2f} at the 95th percentile, {max(every):.2f} at the most")
    return 0


if __name__ == "__main__":
    sys.exit(main())

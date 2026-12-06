#!/usr/bin/env python3
"""drag_lever.py ULG FROM_S TO_S [X,Y,Z]: what the body's turning adds to the rotors' drag as the stereo estimator
reads it (specification K21, K103), from PX4's own log of a flight with the simulator's truth topics
(external/PX4-Autopilot/build/px4_sitl_default/rootfs/0/log/<date>/<time>.ulg), through a window of its clock (a
swing of the attitude). Two lines. The fit: the residual of the drag model across the rotor axis (the reading plus
0.118 1/s of the true body velocity, smoothed over 0.04 s, its mean taken off) and the accelerometer's lever from
the centre of mass that explains it, down the rotor axis (by the angular acceleration) alone and with the part
ahead (by the rate's own acceleration and the yaw's), with what each leaves. The aid: the velocity along the nose
the reading says, a frame of 0.133 s at a time, less the truth, as the estimator weighs it (0.118 1/s at a sigma
of 0.05 m/s^2 under 0.5 m/s^2; 0.109 at 0.26 beyond it and within 0.5 of the truth's; left out otherwise), with
no lever taken out and with X,Y,Z (the accelerometer from the centre of mass, forward, right, down, metres; the
configuration's -0.018,0,0.048 unless given): the plain mean, the weighed mean and the root mean square, and how
the frames were weighed. Host (pyulog).

  python3 tools/drag_lever.py log/tools/efs/stage4/fourteenth/r4867.ulg 103 111
"""
from __future__ import annotations

import sys

import numpy as np
from pyulog import ULog

from rotor_drag_fit import rotation

DRAG_1PS, FAST_DRAG_1PS = 0.118, 0.109
SIGMA_MPS2, FAST_SIGMA_MPS2, MOST_MPS2 = 0.05, 0.26, 0.5
FRAME_S = 0.133


def main() -> int:
    if len(sys.argv) < 4:
        print(__doc__)
        return 2
    low, high = float(sys.argv[2]), float(sys.argv[3])
    lever = np.array([float(v) for v in sys.argv[4].split(",")]) if len(sys.argv) > 4 else np.array([-0.018, 0.0, 0.048])
    log = ULog(sys.argv[1])
    combined = log.get_dataset("sensor_combined").data
    stamps = combined["timestamp"] * 1.0e-6
    reading = np.stack([combined[f"accelerometer_m_s2[{axis}]"] for axis in range(3)], 1)
    rate = np.stack([combined[f"gyro_rad[{axis}]"] for axis in range(3)], 1)
    position = log.get_dataset("vehicle_local_position_groundtruth").data
    attitude = log.get_dataset("vehicle_attitude_groundtruth").data

    def body_velocity(at: np.ndarray) -> np.ndarray:
        velocity = np.stack([np.interp(at, position["timestamp"] * 1.0e-6, position[n]) for n in ("vx", "vy", "vz")], 1)
        q = np.stack([np.interp(at, attitude["timestamp"] * 1.0e-6, attitude[f"q[{i}]"]) for i in range(4)], 1)
        q /= np.linalg.norm(q, axis=1, keepdims=True)
        return np.stack([rotation(row).T @ v for row, v in zip(q, velocity)])

    pick = (stamps >= low) & (stamps <= high)
    width = max(1, int(round(0.04 / np.median(np.diff(stamps)))))

    def smooth(values: np.ndarray) -> np.ndarray:
        return np.stack([np.convolve(values[:, i], np.ones(width) / width, "same") for i in range(values.shape[1])], 1)

    smooth_rate = smooth(rate)
    turn = np.gradient(smooth_rate, stamps, axis=0)[pick]
    p, q, r = smooth_rate[pick].T
    residual = (smooth(reading)[:, :2] + DRAG_1PS * smooth(body_velocity(stamps))[:, :2])[pick]
    residual -= residual.mean(0)
    target = np.concatenate([residual[:, 0], residual[:, 1]])
    down = np.concatenate([turn[:, 1], -turn[:, 0]])
    ahead = np.concatenate([-(q * q + r * r), turn[:, 2] + p * q])
    count = int(pick.sum())
    ahead -= np.concatenate([np.full(count, ahead[:count].mean()), np.full(count, ahead[count:].mean())])
    alone = float((down * target).sum() / (down * down).sum())
    both, *_ = np.linalg.lstsq(np.stack([down, ahead], 1), target, rcond=None)

    def rms(values: np.ndarray) -> float:
        return float(np.sqrt((values ** 2).mean()))

    print(f"fit, {count} samples: the model's residual {rms(target):.3f} m/s^2, correlation with the angular "
          f"acceleration {np.corrcoef(down, target)[0, 1]:+.2f}; the lever down the axis alone {alone:+.4f} m, left "
          f"{rms(target - alone * down):.3f}; down {both[0]:+.4f} and ahead {both[1]:+.4f} m, left "
          f"{rms(target - both[0] * down - both[1] * ahead):.3f}")
    for name, arm in (("no lever", np.zeros(3)), (f"lever {lever[0]:+.3f},{lever[1]:+.3f},{lever[2]:+.3f}", lever)):
        errors, weights = [], []
        for begin in np.arange(low, high - FRAME_S, FRAME_S):
            frame = (stamps >= begin) & (stamps < begin + FRAME_S)
            turned = (rate[frame][-1] - rate[frame][0]) / (stamps[frame][-1] - stamps[frame][0])
            mean_rate = rate[frame].mean(0)
            drag = (reading[frame].mean(0) - np.cross(turned, arm) - np.cross(mean_rate, np.cross(mean_rate, arm)))[:2]
            true = body_velocity(np.array([begin + FRAME_S]))[0]
            if np.linalg.norm(drag) <= MOST_MPS2:
                coefficient, sigma = DRAG_1PS, SIGMA_MPS2
            elif np.linalg.norm(drag + FAST_DRAG_1PS * true[:2]) <= MOST_MPS2:
                coefficient, sigma = FAST_DRAG_1PS, FAST_SIGMA_MPS2
            else:
                coefficient, sigma = FAST_DRAG_1PS, np.inf
            errors.append(-drag[0] / coefficient - true[0])
            weights.append(sigma)
        errors, sigmas = np.array(errors), np.array(weights)
        weight = np.where(np.isfinite(sigmas), 1.0 / sigmas ** 2, 0.0)
        print(f"aid, {name}: {len(errors)} frames, {int((sigmas == SIGMA_MPS2).sum())} at the full weight, "
              f"{int((sigmas == FAST_SIGMA_MPS2).sum())} at the fast flight's, {int(np.isinf(sigmas).sum())} left out; "
              f"the reading's velocity along the nose less the truth: mean {errors.mean():+.2f}, as weighed "
              f"{float((weight * errors).sum() / weight.sum()):+.2f}, rms {rms(errors):.2f} m/s")
    return 0


if __name__ == "__main__":
    sys.exit(main())

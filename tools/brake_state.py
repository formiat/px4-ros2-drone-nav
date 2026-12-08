#!/usr/bin/env python3
"""brake_state.py ULOG LOG FROM_S TO_S [FROM_S TO_S ...]: the stereo estimator's own state against the truth through
windows of a flight (the brake at a satellite signal's loss, roadmap item 39), from its `VIO_FRAME` lines (the
velocity, the roll, the pitch and the accelerometer's bias they carry since 2026-12-08) of a flight's log or of its
replays' (`tools/replay_variant.sh`), and the truth of PX4's own log of the flight (`vehicle_attitude_groundtruth`,
`vehicle_local_position_groundtruth`, on the simulation's clock as the frames' stamps are). One line a window:

- the delay that best lays the estimate's horizontal velocity on the truth's (the truth's that long before; scanned
  over -0.3 to +0.3 s) and the rms velocity error with no delay and at it: a deceleration the estimate takes late
  reads as a delay, and leaves it ahead of the truth by the delay times the speed it lost;
- the roll's and the pitch's error (the median), and the acceleration along the motion the pitch's error makes of
  gravity;
- the accelerometer's bias the filter holds (body forward, right, down; the median).

Host (pyulog).

  python3 tools/brake_state.py log/tools/efs/stage4/fourteenth/r4867.ulg ros_replay.log 58.5 62.5 100 112
"""
from __future__ import annotations

import re
import sys

import numpy as np
from pyulog import ULog

FRAME = re.compile(r"VIO_FRAME stamp_s=([\d.]+) .*roll=([-\d.]+) pitch=([-\d.]+) velocity=\(([-\d.]+),([-\d.]+),"
                   r"[-\d.]+\) accelerometer_bias=\(([-\d.]+),([-\d.]+),([-\d.]+)\)")


def main() -> int:
    if len(sys.argv) < 5 or len(sys.argv) % 2 == 0:
        print(__doc__)
        return 2
    log = ULog(sys.argv[1], ["vehicle_attitude_groundtruth", "vehicle_local_position_groundtruth"])
    data = {entry.name: entry.data for entry in log.data_list}
    attitude, motion = data["vehicle_attitude_groundtruth"], data["vehicle_local_position_groundtruth"]
    attitude_s, motion_s = attitude["timestamp"] * 1e-6, motion["timestamp"] * 1e-6
    w, x, y, z = (attitude[f"q[{i}]"] for i in range(4))
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    with open(sys.argv[2], encoding="utf-8", errors="ignore") as source:
        frames = np.array([[float(v) for v in m.groups()] for m in map(FRAME.search, source) if m])
    if len(frames) == 0:
        print(f"{sys.argv[2]}: no VIO_FRAME line with the estimate's state")
        return 1
    bounds = [float(v) for v in sys.argv[3:]]
    for begin, end in zip(bounds[::2], bounds[1::2]):
        inside = (frames[:, 0] >= begin) & (frames[:, 0] <= end)
        stamps, velocity = frames[inside, 0], frames[inside, 3:5]

        def rms(delay: float) -> float:
            true = np.stack([np.interp(stamps - delay, motion_s, motion[n]) for n in ("vx", "vy")], 1)
            return float(np.sqrt(np.mean(np.sum((velocity - true) ** 2, axis=1))))

        delays = np.arange(-0.3, 0.3001, 0.005)
        errors = [rms(delay) for delay in delays]
        best = int(np.argmin(errors))
        roll_error = np.degrees(np.median(frames[inside, 1] - np.interp(stamps, attitude_s, roll)))
        pitch_error = np.degrees(np.median(frames[inside, 2] - np.interp(stamps, attitude_s, pitch)))
        bias = np.median(frames[inside, 5:8], axis=0)
        print(f"{begin:6.1f} to {end:6.1f} s ({int(inside.sum())} frames): the velocity {rms(0.0):.3f} m/s rms, "
              f"{errors[best]:.3f} laid {delays[best]:+.3f} s late; roll {roll_error:+.2f} deg, pitch "
              f"{pitch_error:+.2f} deg ({9.80665 * np.sin(np.radians(pitch_error)):+.3f} m/s2 of gravity); the "
              f"accelerometer's bias ({bias[0]:+.3f}, {bias[1]:+.3f}, {bias[2]:+.3f}) m/s2")
    return 0


if __name__ == "__main__":
    sys.exit(main())

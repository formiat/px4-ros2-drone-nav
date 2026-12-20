#!/usr/bin/env python3
"""down_flow.py RECORD [--from S --to S] [--out CSV] [--source CSV]: the velocity a camera that looks down reads
from the floor's optical flow with the rangefinder beside it (the goal of 2026-12-18, part 2: the camera down as a
source of an unobserved axis), a frame pair a row.

RECORD is a record of tools/lio/record_axis_flight.sh: evaluation_down.bin and frames.csv (640 x 480 grey, 90
degrees across, at the rangefinder's place, looking straight down: the image's top is the vehicle's nose, its
left the vehicle's left), tof_down.csv (stamp_ns, range_m: the rangefinder's median return, empty beyond its 2.8
m), imu.csv (the gyroscope: the turn between two frames is taken off the flow) and gz_pose.csv (the truth, for
the comparison alone). For each pair of frames in a row: corners of the first (Shi-Tomasi), tracked into the
second (pyramidal Lucas-Kanade) and back, kept where the way back returns within half a pixel; a reading when 20
tracks or more are kept and the rangefinder has a return; the body's velocity forward and left from the tracks'
median displacement on the floor under a level camera at the rangefinder's height. Written by --out: stamp_s, the
frame's mean and 95th percentile of brightness, corners, tracks kept, the range, the reading (forward, left, m/s)
and the truth's (forward, left); by --source the readings alone, turned into the world by the true heading
(stamp_s, east_mps, north_mps), as tools/lio/axis_source_stretches.py reads a source. Host (OpenCV, numpy)."""
from __future__ import annotations

import argparse
import csv
import math

import cv2
import numpy as np

FOCAL_PX = 320.0
CENTRE = (319.5, 239.5)
MINIMUM_TRACKS = 20


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("record")
    parser.add_argument("--from", dest="begin", type=float, default=0.0)
    parser.add_argument("--to", dest="end", type=float, default=1.0e9)
    parser.add_argument("--out")
    parser.add_argument("--source", help="the readings as a source of tools' measure: stamp_s,east_mps,north_mps")
    args = parser.parse_args()
    rows = [r for r in csv.DictReader(open(f"{args.record}/frames.csv")) if r["side"] == "evaluation_down"]
    rows = [r for r in rows if args.begin <= float(r["stamp_s"]) <= args.end]
    tof = np.loadtxt(f"{args.record}/tof_down.csv", delimiter=",", ndmin=2)
    imu = np.loadtxt(f"{args.record}/imu.csv", delimiter=",", ndmin=2)
    truth = np.array([[float(v) for v in r[:8]] for r in csv.reader(open(f"{args.record}/gz_pose.csv")) if len(r) >= 8])
    data = np.memmap(f"{args.record}/evaluation_down.bin", dtype=np.uint8, mode="r")

    def frame(row: dict) -> np.ndarray:
        w, h, at = int(row["width"]), int(row["height"]), int(row["byte_offset"])
        return np.asarray(data[at:at + w * h]).reshape(h, w)

    def true_yaw(t: float) -> float:
        w, x, y, z = truth[min(int(np.searchsorted(truth[:, 0], t)), len(truth) - 1), 4:8]
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def true_body_velocity(t: float) -> tuple[float, float]:
        east = (np.interp(t + 0.1, truth[:, 0], truth[:, 1]) - np.interp(t - 0.1, truth[:, 0], truth[:, 1])) / 0.2
        north = (np.interp(t + 0.1, truth[:, 0], truth[:, 2]) - np.interp(t - 0.1, truth[:, 0], truth[:, 2])) / 0.2
        yaw = true_yaw(t)
        return (east * math.cos(yaw) + north * math.sin(yaw), -east * math.sin(yaw) + north * math.cos(yaw))

    source = open(args.source, "w") if args.source else None
    if source:
        source.write("stamp_s,east_mps,north_mps\n")

    out = csv.writer(open(args.out, "w")) if args.out else None
    if out:
        out.writerow(["stamp_s", "mean", "p95", "corners", "tracks", "range_m", "forward_mps", "left_mps",
                      "true_forward_mps", "true_left_mps"])
    previous = None
    readings = 0
    pairs = 0
    for row in rows:
        t = float(row["stamp_s"])
        image = frame(row)
        if previous is not None:
            t0, first = previous
            pairs += 1
            corners = cv2.goodFeaturesToTrack(first, maxCorners=300, qualityLevel=0.02, minDistance=10)
            kept = 0
            forward = left = math.nan
            k = int(np.searchsorted(tof[:, 0], 0.5 * (t0 + t) * 1.0e9))
            k = min(max(k, 0), len(tof) - 1)
            height = tof[k, 1] if abs(tof[k, 0] * 1.0e-9 - 0.5 * (t0 + t)) < 0.3 else math.nan
            if k > 0 and abs(tof[k - 1, 0] * 1.0e-9 - 0.5 * (t0 + t)) < abs(tof[k, 0] * 1.0e-9 - 0.5 * (t0 + t)):
                height = tof[k - 1, 1]
            if corners is not None and len(corners) >= MINIMUM_TRACKS:
                there, ok1, _ = cv2.calcOpticalFlowPyrLK(first, image, corners, None, winSize=(21, 21), maxLevel=3)
                back, ok2, _ = cv2.calcOpticalFlowPyrLK(image, first, there, None, winSize=(21, 21), maxLevel=3)
                good = (ok1.ravel() == 1) & (ok2.ravel() == 1) & \
                    (np.linalg.norm((back - corners).reshape(-1, 2), axis=1) < 0.5)
                kept = int(good.sum())
                if kept >= MINIMUM_TRACKS and math.isfinite(height) and height > 0.0:
                    a = corners.reshape(-1, 2)[good]
                    b = there.reshape(-1, 2)[good]
                    # The turn between the frames, off the flow: the gyroscope's mean over the interval (the
                    # body's forward-right-down rates), roll moving the floor across the image, pitch along it.
                    sel = (imu[:, 0] >= t0 * 1.0e9) & (imu[:, 0] <= t * 1.0e9)
                    rate = imu[sel, 1:4].mean(axis=0) if sel.any() else np.zeros(3)
                    dt = t - t0
                    flow = np.median(b - a, axis=0)
                    flow_u = flow[0] - FOCAL_PX * rate[0] * dt
                    flow_v = flow[1] - FOCAL_PX * rate[1] * dt
                    # The floor moves down the image as the vehicle goes forward, and to the right as it goes left.
                    forward = flow_v * height / FOCAL_PX / dt
                    left = flow_u * height / FOCAL_PX / dt
                    readings += 1
                    if source:
                        # Turned into the world by the true heading: the heading is not what this source is asked for.
                        yaw = true_yaw(0.5 * (t0 + t))
                        source.write("%.3f,%.4f,%.4f\n" % (0.5 * (t0 + t),
                                                             forward * math.cos(yaw) - left * math.sin(yaw),
                                                             forward * math.sin(yaw) + left * math.cos(yaw)))
            true_forward, true_left = true_body_velocity(0.5 * (t0 + t))
            if out:
                out.writerow([f"{t:.3f}", f"{first.mean():.1f}", int(np.percentile(first, 95)),
                              0 if corners is None else len(corners), kept,
                              "" if not math.isfinite(height) else f"{height:.3f}",
                              "" if not math.isfinite(forward) else f"{forward:.3f}",
                              "" if not math.isfinite(left) else f"{left:.3f}", f"{true_forward:.3f}", f"{true_left:.3f}"])
        previous = (t, image)
    print(f"{args.record}: {pairs} frame pairs, {readings} with a reading ({readings / max(pairs, 1):.3f})")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""field_level.py RECORD REPLAY_CSV: whose level turns the magnetometer's field better (specification K133). Over a
record of tools/lio/record_axis_flight.sh (gz_pose.csv, attitude.csv, mag.csv) and a replay of it
(tools/lio/replay_lio.cpp's out=): the level's error against the truth (roll and pitch together) of the replay's
estimate and of the autopilot's attitude, and the heading the field reads off the true one when it is turned by
each level with the TRUE heading, so that what is left is the level's error and the sensor's noise: scan by scan
and smoothed over 500 scans (50 s). The true level's line is the sensor alone."""
import csv, sys
import numpy as np
def rp_from_q(w, x, y, z):
    return np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
def rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.stack([np.stack([cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], -1),
                     np.stack([sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], -1),
                     np.stack([-sp, cp * sr, cp * cr], -1)], -2)
record, replay = sys.argv[1], sys.argv[2]
truth = np.array([[float(v) for v in row[:8]] for row in csv.reader(open(f"{record}/gz_pose.csv")) if len(row) >= 9])
rep = np.loadtxt(replay, delimiter=","); t = rep[:, 0] * 1e-9
att = np.loadtxt(f"{record}/attitude.csv", delimiter=","); mag = np.loadtxt(f"{record}/mag.csv", delimiter=",")
q = truth[:, 4:8].copy()
for i in range(1, len(q)):
    if np.dot(q[i], q[i - 1]) < 0: q[i] = -q[i]
Q = np.stack([np.interp(t, truth[:, 0], q[:, k]) for k in range(4)], 1); Q /= np.linalg.norm(Q, axis=1, keepdims=True)
w, x, y, z = Q.T
# The truth is body FLU to world ENU; as FRD to NED: roll the same, pitch the opposite sign, yaw = pi/2 - yaw_enu.
roll_t, pitch_enu = rp_from_q(w, x, y, z); pitch_t = -pitch_enu
yaw_t = np.pi / 2 - np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
qa = att[:, 1:5].copy()
for i in range(1, len(qa)):
    if np.dot(qa[i], qa[i - 1]) < 0: qa[i] = -qa[i]
A = np.stack([np.interp(t, att[:, 0] * 1e-9, qa[:, k]) for k in range(4)], 1); A /= np.linalg.norm(A, axis=1, keepdims=True)
roll_a, pitch_a = rp_from_q(*A.T)
roll_e, pitch_e = rep[:, 13], rep[:, 14]
k = np.clip(np.searchsorted(mag[:, 0] * 1e-9, t), 0, len(mag) - 1); f = mag[k, 1:4]
fly = t > t[0] + 30
def deg(v): return np.degrees(v)
out = []
for name, r, p in (("the estimate's level", roll_e, pitch_e), ("the autopilot's level", roll_a, pitch_a), ("the true level", roll_t, pitch_t)):
    er, ep = deg(r - roll_t)[fly], deg(p - pitch_t)[fly]
    tilt = np.hypot(er, ep)
    world = np.einsum("nij,nj->ni", rot(r, p, yaw_t), f)
    psi = deg(np.unwrap(np.arctan2(world[:, 1], world[:, 0]))); psi -= psi[~fly].mean()
    kernel = np.ones(500) / 500; smooth = np.convolve(psi, kernel, mode="same")[fly][250:-250]
    out.append(f"  {name}: the level's error p50 {np.median(tilt):.3f} p95 {np.percentile(tilt,95):.3f} deg; the heading it reads off the true one: scan by scan p95 {np.percentile(np.abs(psi[fly]),95):.2f} deg, over 50 s p50 {np.median(np.abs(smooth)):.3f} p95 {np.percentile(np.abs(smooth),95):.3f} most {np.abs(smooth).max():.3f} deg")
print(replay.split("/")[-1]); print("\n".join(out))

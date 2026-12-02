#!/usr/bin/env python3
"""Make a synthetic SLAM-style trajectory from a ground-truth TUM file, to test align_traj.py.

Mimics what RTAB-Map hands over: poses in a map frame whose origin is the first camera pose,
for a ROS body-style camera frame (x forward, y left, z up) instead of the optical frame.
Options add a known drift or thin the poses out like keyframes.

  --drift "dx dy dz dyaw_deg"   error growing linearly from 0 at the start to this at the end:
                                translation (m) and a rotation about the map z axis (deg)
  --rate HZ                     keep at most one pose per 1/HZ s (0 = keep all)
  --drop "A B"                  remove the poses between fractions A and B of the duration
                                (tracking lost)
"""
import argparse

import numpy as np
from scipy.spatial.transform import Rotation

BODY_TO_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("gt")
    ap.add_argument("out")
    ap.add_argument("--drift", default="0 0 0 0")
    ap.add_argument("--rate", type=float, default=0.0)
    ap.add_argument("--drop", help="fractions 'A B' of the duration with no pose")
    a = ap.parse_args()

    g = np.loadtxt(a.gt, comments="#", ndmin=2)
    g = g[np.argsort(g[:, 0], kind="stable")]
    g = g[np.unique(g[:, 0], return_index=True)[1]]
    if a.rate > 0:
        keep, last = [], -np.inf
        for i, t in enumerate(g[:, 0]):
            if t - last >= 1.0 / a.rate:
                keep.append(i)
                last = t
        g = g[keep]
    if a.drop:
        lo, hi = [float(v) for v in a.drop.split()]
        f = (g[:, 0] - g[0, 0]) / (g[-1, 0] - g[0, 0])
        g = g[(f < lo) | (f > hi)]
    t = g[:, 0]
    T = np.tile(np.eye(4), (len(g), 1, 1))
    T[:, :3, :3] = Rotation.from_quat(g[:, 4:8]).as_matrix()
    T[:, :3, 3] = g[:, 1:4]

    T = np.linalg.inv(T[0]) @ T                     # map frame = first camera pose
    T[:, :3, :3] = T[:, :3, :3] @ BODY_TO_OPTICAL.T  # report camera_link instead of the optical frame

    dx, dy, dz, dyaw = [float(v) for v in a.drift.split()]
    s = (t - t[0]) / (t[-1] - t[0])
    for i in range(len(T)):
        D = np.eye(4)
        D[:3, :3] = Rotation.from_euler("z", s[i] * dyaw, degrees=True).as_matrix()
        D[:3, 3] = s[i] * np.array([dx, dy, dz])
        T[i] = D @ T[i]

    q = Rotation.from_matrix(T[:, :3, :3]).as_quat()
    with open(a.out, "w") as f:
        f.write("# synthetic SLAM trajectory (camera_link in map frame)\n")
        for ti, Ti, qi in zip(t, T, q):
            p = Ti[:3, 3]
            f.write(f"{ti:.6f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {qi[0]:.6f} {qi[1]:.6f} {qi[2]:.6f} {qi[3]:.6f}\n")


if __name__ == "__main__":
    main()

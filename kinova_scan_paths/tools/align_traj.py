#!/usr/bin/env python3
"""Align a SLAM camera trajectory (TUM format) to base_link, for locate_cups.py --poses.

A SLAM system (e.g. RTAB-Map) reports poses in its own map frame, which starts wherever the
camera was at the first frame, and often for a frame other than the camera optical frame.
locate_cups.py needs the camera optical frame (z forward, x right, y down) in base_link.
This tool fixes both and writes a new TUM file; it does not change locate_cups.py's method.

Steps
  1. Read the SLAM trajectory (t x y z qx qy qz qw), sorted by time, duplicate stamps dropped.
     --time-offset is added to its stamps (if SLAM re-stamped the images).
  2. Convert each pose to the camera optical frame:
       --frame optical    poses already are the optical frame (default)
       --frame ros-body   poses are a ROS body-style camera frame (camera_link: x forward,
                          y left, z up) at the same origin; applies the fixed optical rotation
       --extrinsic "x y z qx qy qz qw"
                          pose of the optical frame in the reported frame (any offset,
                          e.g. when SLAM reports base_link or a camera_link with an offset)
  3. Find T_base_map, the map frame in base_link, from a reference trajectory of the camera
     optical frame in base_link (normally tum/groundtruth.txt, i.e. the arm's forward kinematics):
       --method anchor    from one time only: T_base_map = T_ref(t0) * T_slam(t0)^-1.
                          t0 = first SLAM pose inside the reference (or --anchor-time).
                          Only the start pose is used, which on the real robot is known from
                          the arm, so drift after t0 still shows in the cup positions. (default)
       --method fit       least-squares rigid fit (Umeyama, no scale) of all SLAM positions to
                          the reference. Uses the whole reference, so it hides part of the SLAM
                          error: use it to evaluate a trajectory, not to locate the cups.
  4. Write T_base_map * T_slam for every pose, and print the error against the reference
     at the SLAM stamps (position RMSE / max, rotation mean / max).

Example
  python3 tools/align_traj.py rtabmap_poses.txt --ref scan_data/P1_raster/tum/groundtruth.txt \\
      --frame ros-body --out scan_data/P1_raster/slam_base_link.txt
  python3 tools/locate_cups.py scan_data/P1_raster --poses scan_data/P1_raster/slam_base_link.txt \\
      --out locate-results/P1_raster_slam
"""
import argparse
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

# Pose of the optical frame (z forward, x right, y down) in a ROS body-style camera frame
# (x forward, y left, z up): rpy (-pi/2, 0, -pi/2), the usual *_optical_frame joint.
BODY_TO_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def load_tum(path):
    a = np.loadtxt(path, comments="#", ndmin=2)
    if a.shape[1] < 8:
        raise SystemExit(f"{path}: expected 8 columns (t x y z qx qy qz qw), got {a.shape[1]}")
    a = a[np.argsort(a[:, 0], kind="stable")]
    a = a[np.unique(a[:, 0], return_index=True)[1]]
    T = np.tile(np.eye(4), (len(a), 1, 1))
    T[:, :3, :3] = Rotation.from_quat(a[:, 4:8]).as_matrix()
    T[:, :3, 3] = a[:, 1:4]
    return a[:, 0], T


def interp(t_ref, T_ref, t):
    """Reference poses at times t (all inside the reference's time range)."""
    T = np.tile(np.eye(4), (len(t), 1, 1))
    T[:, :3, :3] = Slerp(t_ref, Rotation.from_matrix(T_ref[:, :3, :3]))(t).as_matrix()
    for k in range(3):
        T[:, k, 3] = np.interp(t, t_ref, T_ref[:, k, 3])
    return T


def pose_from_string(s):
    v = [float(x) for x in s.replace(",", " ").split()]
    if len(v) != 7:
        raise SystemExit("--extrinsic needs 7 numbers: x y z qx qy qz qw")
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(v[3:]).as_matrix()
    T[:3, 3] = v[:3]
    return T


def umeyama_rigid(src, dst):
    """R, t minimising |R src + t - dst|^2 (no scale)."""
    ms, md = src.mean(0), dst.mean(0)
    U, _, Vt = np.linalg.svd((dst - md).T @ (src - ms))
    S = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    R = U @ S @ Vt
    return R, md - R @ ms


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("slam", help="SLAM trajectory, TUM format")
    ap.add_argument("--ref", required=True, help="reference trajectory of the camera optical frame in base_link "
                                                 "(e.g. <scan>/tum/groundtruth.txt)")
    ap.add_argument("--out", required=True, help="aligned trajectory to write (TUM format)")
    ap.add_argument("--frame", choices=("optical", "ros-body"), default="optical",
                    help="frame the SLAM poses describe (ignored with --extrinsic)")
    ap.add_argument("--extrinsic", help="pose of the optical frame in the SLAM-reported frame: 'x y z qx qy qz qw'")
    ap.add_argument("--method", choices=("anchor", "fit"), default="anchor")
    ap.add_argument("--anchor-time", type=float, help="time to anchor at (default: first SLAM pose inside --ref)")
    ap.add_argument("--time-offset", type=float, default=0.0, help="added to the SLAM stamps (s)")
    a = ap.parse_args()

    t_s, T_s = load_tum(a.slam)
    t_s = t_s + a.time_offset
    t_r, T_r = load_tum(a.ref)

    if a.extrinsic:
        T_fix = pose_from_string(a.extrinsic)
    else:
        T_fix = np.eye(4)
        if a.frame == "ros-body":
            T_fix[:3, :3] = BODY_TO_OPTICAL
    T_s = T_s @ T_fix

    inside = (t_s >= t_r[0]) & (t_s <= t_r[-1])
    if not inside.any():
        raise SystemExit(f"no SLAM stamp inside the reference time range: SLAM {t_s[0]:.3f}..{t_s[-1]:.3f} s, "
                         f"reference {t_r[0]:.3f}..{t_r[-1]:.3f} s. Wrong stamps? See --time-offset.")
    T_r_at = interp(t_r, T_r, t_s[inside])

    if a.method == "anchor":
        t0 = a.anchor_time if a.anchor_time is not None else t_s[inside][0]
        if not t_r[0] <= t0 <= t_r[-1]:
            raise SystemExit(f"--anchor-time {t0} is outside the reference ({t_r[0]:.3f}..{t_r[-1]:.3f} s)")
        if not t_s[0] <= t0 <= t_s[-1]:
            raise SystemExit(f"--anchor-time {t0} is outside the SLAM trajectory ({t_s[0]:.3f}..{t_s[-1]:.3f} s)")
        T_base_map = interp(t_r, T_r, np.array([t0]))[0] @ np.linalg.inv(interp(t_s, T_s, np.array([t0]))[0])
        how = f"anchored at t={t0:.3f} s"
    else:
        if inside.sum() < 3:
            raise SystemExit("--method fit needs at least 3 SLAM poses inside the reference")
        R, t = umeyama_rigid(T_s[inside, :3, 3], T_r_at[:, :3, 3])
        T_base_map = np.eye(4)
        T_base_map[:3, :3], T_base_map[:3, 3] = R, t
        how = f"rigid fit to {inside.sum()} reference poses (evaluation only: uses the whole reference)"

    T_out = T_base_map @ T_s
    q = Rotation.from_matrix(T_out[:, :3, :3]).as_quat()
    with open(a.out, "w") as f:
        f.write(f"# camera optical frame in base_link, aligned from {a.slam} ({how}): "
                f"timestamp tx ty tz qx qy qz qw\n")
        for ti, T, qi in zip(t_s, T_out, q):
            p = T[:3, 3]
            f.write(f"{ti:.6f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {qi[0]:.6f} {qi[1]:.6f} {qi[2]:.6f} {qi[3]:.6f}\n")

    e_pos = np.linalg.norm(T_out[inside, :3, 3] - T_r_at[:, :3, 3], axis=1) * 1000
    rel = np.einsum("nji,njk->nik", T_r_at[:, :3, :3], T_out[inside, :3, :3])
    e_rot = np.degrees(Rotation.from_matrix(rel).magnitude())
    gaps = np.diff(t_s)
    print(f"{how}")
    print(f"T_base_map: xyz {np.round(T_base_map[:3, 3], 4).tolist()}  "
          f"rpy {np.round(Rotation.from_matrix(T_base_map[:3, :3]).as_euler('xyz'), 4).tolist()} rad")
    print(f"{len(t_s)} poses ({inside.sum()} inside the reference), spacing median {np.median(gaps) if len(gaps) else 0:.3f} s, "
          f"max {gaps.max() if len(gaps) else 0:.3f} s")
    print(f"vs reference: position RMSE {np.sqrt(np.mean(e_pos ** 2)):.1f} mm, max {e_pos.max():.1f} mm; "
          f"rotation mean {e_rot.mean():.2f} deg, max {e_rot.max():.2f} deg")
    in_gaps = gaps[gaps > 0.1].sum() / (t_s[-1] - t_s[0]) if len(gaps) else 0.0
    if in_gaps > 0.05:
        print(f"warning: {100 * in_gaps:.0f}% of the time is in pose gaps > 0.1 s (max {gaps.max():.2f} s); "
              f"locate_cups.py skips frames in gaps > --max-pose-gap (0.1 s). "
              f"For RTAB-Map export a pose per frame (Rtabmap/DetectionRate 0, RGBD/LinearUpdate 0, "
              f"RGBD/AngularUpdate 0).", file=sys.stderr)
    print(f"wrote {a.out}")


if __name__ == "__main__":
    main()

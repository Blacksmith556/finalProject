#!/usr/bin/env python3
"""Locate the three cups (red, green, blue) from a TUM RGB-D export.

Standalone starter code: it only reads the files written by tools/bag_to_tum.py and a camera
trajectory, and does not use the rest of the package.

Pipeline
  1. Read every RGB/depth pair from associations.txt and the camera pose at its time
     (default: tum/groundtruth.txt; pass --poses for a SLAM trajectory in TUM format).
  2. Fit the table plane once with RANSAC on depth points fused from a subset of frames.
  3. Per frame: back-project the depth, keep pixels between --min-height and cup height + margin
     above the table, cut at depth jumps, split into connected regions, and label each region
     red / green / blue by its pixel colours. Regions that are too wide for a cup or outside the
     --roi are dropped.
  4. Per detected cup: project its points onto the table plane and fit a circle of the known
     radius to the side-wall points (or take the centre of the top face if only that is seen).
     The estimate is where the cup's axis meets the table.
  5. Fuse the estimates of each cup over all frames: median, drop estimates farther than --gate
     from it, then a weighted mean.

Output (in --out, default <scan>/cups):
  cups.json             fused position of each cup, spread, number of frames used, error vs --truth
  detections.csv        every per-frame estimate
  topdown.png           per-frame estimates, fused positions and truth, seen from above
  debug/*.png           detections drawn on a few frames (--debug N)

The positions are in the frame of the poses. Ground truth poses are in base_link; a SLAM
trajectory must be aligned to base_link first (tools/align_traj.py) for the --roi and the
comparison with --truth to make sense. It must also give a pose near every frame: frames with
no pose within --max-pose-gap are skipped, and a warning is printed if more than 5% are.
"""
import argparse
import csv
import json
import os
import sys

import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp

CUPS = ("red", "green", "blue")
DRAW = {"red": (255, 40, 40), "green": (40, 220, 60), "blue": (60, 120, 255)}
# Where the cups start in the simulated world (sim/worlds/scan_table.sdf.in): base_link,
# centre of the cup's base on the table. Only valid if nothing knocked them over.
SIM_TRUTH = {"red": [0.33, -0.10, 0.0], "green": [0.45, 0.08, 0.0], "blue": [0.50, -0.12, 0.0]}


# ---------------------------------------------------------------- input

def load_camera(tum):
    with open(os.path.join(tum, "camera.yaml")) as f:
        c = yaml.safe_load(f)
    return (float(c["fx"]), float(c["fy"]), float(c["cx"]), float(c["cy"])), float(c.get("depth_factor", 5000.0))


def load_frames(tum):
    frames = []
    with open(os.path.join(tum, "associations.txt")) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            t_rgb, rgb, _, depth = line.split()[:4]
            frames.append((float(t_rgb), os.path.join(tum, rgb), os.path.join(tum, depth)))
    return frames


class Trajectory:
    """TUM trajectory (t x y z qx qy qz qw) of the camera optical frame, interpolated in time."""

    def __init__(self, path, max_gap):
        a = np.loadtxt(path, comments="#", ndmin=2)
        a = a[np.argsort(a[:, 0], kind="stable")]
        a = a[np.unique(a[:, 0], return_index=True)[1]]
        self.t, self.p = a[:, 0], a[:, 1:4]
        self.slerp = Slerp(self.t, Rotation.from_quat(a[:, 4:8]))
        self.max_gap = max_gap

    def at(self, t):
        if t < self.t[0] or t > self.t[-1]:
            return None
        j = np.searchsorted(self.t, t)
        if self.t[j] != t and self.t[j] - self.t[j - 1] > self.max_gap:
            return None  # no pose close enough on both sides (e.g. SLAM lost tracking)
        p = np.array([np.interp(t, self.t, self.p[:, k]) for k in range(3)])
        return self.slerp([t]).as_matrix()[0], p


def read_depth(path, factor):
    return np.asarray(Image.open(path), dtype=np.float32) / factor


def pixel_rays(K, shape):
    fx, fy, cx, cy = K
    h, w = shape
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    return np.dstack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)])


# ---------------------------------------------------------------- table plane

def fit_table_plane(frames, traj, rays, factor, args, rng):
    """RANSAC plane on depth points from up to 40 frames; normal points towards the cameras."""
    pts, cams = [], []
    for t, _, depth_path in frames[:: max(1, len(frames) // 40)]:
        pose = traj.at(t)
        if pose is None:
            continue
        R, c = pose
        d = read_depth(depth_path, factor)
        ok = np.flatnonzero(((d > args.min_depth) & (d < args.max_depth)).ravel())
        if len(ok) == 0:
            continue
        pick = rng.choice(ok, min(800, len(ok)), replace=False)
        pts.append((rays.reshape(-1, 3)[pick] * d.ravel()[pick, None]) @ R.T + c)
        cams.append(c)
    if not pts:
        gaps = np.diff(traj.t)
        raise SystemExit(f"no frames with both depth and a pose: check --poses and the time ranges "
                         f"(frames {frames[0][0]:.3f}..{frames[-1][0]:.3f} s, poses {traj.t[0]:.3f}..{traj.t[-1]:.3f} s, "
                         f"pose spacing median {np.median(gaps) if len(gaps) else 0:.3f} s vs --max-pose-gap "
                         f"{args.max_pose_gap} s; SLAM keyframes only?)")
    P = np.concatenate(pts)
    best_n, best = -1, None
    for _ in range(400):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((P - a) @ n) < args.plane_thresh
        if inl.sum() > best_n:
            best_n, best = inl.sum(), inl
    Q = P[best]
    centre = Q.mean(0)
    n = np.linalg.svd(Q - centre, full_matrices=False)[2][2]
    d = -n @ centre
    if n @ np.mean(cams, 0) + d < 0:
        n, d = -n, -d
    return n, d, best_n / len(P)


def plane_basis(n, d):
    helper = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(n, helper)
    e1 /= np.linalg.norm(e1)
    return -d * n, e1, np.cross(n, e1)  # origin on the plane, two in-plane axes


# ---------------------------------------------------------------- per frame

def classify(pix, args):
    """Red / green / blue by majority of clearly coloured pixels, or None."""
    pix = pix.astype(np.int16)
    s = np.sort(pix, axis=1)
    strong = (s[:, 2] - s[:, 1]) > args.color_margin
    if strong.sum() < args.min_pixels // 2:
        return None
    votes = np.bincount(pix[strong].argmax(1), minlength=3)
    k = int(votes.argmax())
    return CUPS[k] if votes[k] >= 0.7 * strong.sum() else None


def segment(rgb, depth, R, c, rays, plane, args):
    """Labelled cup pixels in one frame: {colour: (pixel mask, world points, heights)}."""
    n, d = plane
    valid = (depth > args.min_depth) & (depth < args.max_depth)
    pw = (rays * depth[..., None]) @ R.T + c
    h = pw @ n + d
    mask = valid & (h > args.min_height) & (h < args.cup_height + args.height_margin)

    # Cut at depth jumps, so a cup in front of another object becomes its own region.
    jx = np.abs(np.diff(depth, axis=1)) > args.edge_jump
    jy = np.abs(np.diff(depth, axis=0)) > args.edge_jump
    edge = np.zeros_like(mask)
    edge[:, 1:] |= jx
    edge[:, :-1] |= jx
    edge[1:, :] |= jy
    edge[:-1, :] |= jy
    mask = ndimage.binary_opening(mask & ~edge, iterations=1)

    labels, _ = ndimage.label(mask)
    found = {}
    for i, sl in enumerate(ndimage.find_objects(labels), 1):
        if sl is None:
            continue
        comp = labels[sl] == i
        if comp.sum() < args.min_pixels:
            continue
        colour = classify(rgb[sl][comp], args)
        if colour is None:
            continue
        full = np.zeros(mask.shape, bool)
        full[sl] = comp
        if colour in found:  # one cup split in two by an occluder: merge
            full |= found[colour][0]
        found[colour] = (full, pw[full], h[full])
    return found


def cup_centre(P, h, cam, basis, args):
    """Point where the cup axis meets the table, from its visible points; None if not a cup."""
    o, e1, e2 = basis
    q = np.stack([(P - o) @ e1, (P - o) @ e2], 1)
    r = args.cup_radius
    if np.ptp(q, axis=0).max() > 2 * r + args.extent_margin:
        return None  # too wide for one cup (backdrop strip, two cups merged, ...)
    side = h < args.cup_height - args.top_band
    info = {"points": int(len(P)), "height": float(np.percentile(h, 98))}
    if side.sum() >= args.min_points:
        qs = q[side]
        if len(qs) > 3000:
            qs = qs[np.random.default_rng(0).choice(len(qs), 3000, replace=False)]
        cam2 = np.array([(cam - o) @ e1, (cam - o) @ e2])
        away = qs.mean(0) - cam2
        c0 = qs.mean(0) + 0.5 * r * away / (np.linalg.norm(away) + 1e-9)  # visible wall faces the camera
        res = least_squares(lambda x: np.linalg.norm(qs - x, axis=1) - r, c0, loss="soft_l1", f_scale=0.004)
        rms = float(np.sqrt(np.mean(res.fun ** 2)))
        if rms > args.max_fit_rms:
            return None
        centre, info["method"], info["fit_rms"] = res.x, "side", rms
    elif (~side).sum() >= args.min_points and np.ptp(q[~side], axis=0).min() > 1.7 * r:
        # Top face only, and (nearly) all of it: a partly seen disk (cup at the image edge) is biased.
        centre, info["method"], info["fit_rms"] = q[~side].mean(0), "top", float("nan")
    else:
        return None
    return o + centre[0] * e1 + centre[1] * e2, info


def in_roi(p, roi):
    return roi is None or (roi[0] <= p[0] <= roi[1] and roi[2] <= p[1] <= roi[3])


# ---------------------------------------------------------------- fusion and output

def fuse(estimates, gate):
    X = np.array([e["pos"] for e in estimates])
    w = np.sqrt([e["points"] for e in estimates])
    med = np.median(X, 0)
    keep = np.linalg.norm(X - med, axis=1) < gate
    if not keep.any():
        return None
    for e, k in zip(estimates, keep):
        e["inlier"] = bool(k)
    return {
        "position": np.average(X[keep], 0, w[keep]).round(4).tolist(),
        "std": X[keep].std(0).round(4).tolist(),
        "frames_used": int(keep.sum()),
        "frames_rejected": int((~keep).sum()),
        "height_est": round(float(np.median([e["height"] for e, k in zip(estimates, keep) if k])), 4),
    }


def save_debug(path, rgb, found, accepted):
    img = rgb.astype(np.float32).copy()
    for colour, (mask, _, _) in found.items():
        img[mask] = 0.45 * img[mask] + 0.55 * np.array(DRAW[colour])
    out = Image.fromarray(img.astype(np.uint8))
    dr = ImageDraw.Draw(out)
    for colour, (mask, _, _) in found.items():
        ys, xs = np.nonzero(mask)
        tag = colour if colour in accepted else colour + " (rejected)"
        dr.text((int(xs.mean()) - 15, int(ys.min()) - 12), tag, fill=(255, 255, 255))
    out.save(path)


def save_topdown(path, detections, result, truth, r):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6, 6))
    for colour in CUPS:
        col = np.array(DRAW[colour]) / 255
        pts = np.array([e["pos"] for e in detections if e["cup"] == colour and e.get("inlier")] or np.zeros((0, 3)))
        out = np.array([e["pos"] for e in detections if e["cup"] == colour and not e.get("inlier")] or np.zeros((0, 3)))
        if len(pts):
            ax.scatter(pts[:, 0], pts[:, 1], s=6, color=col, alpha=0.35)
        if len(out):
            ax.scatter(out[:, 0], out[:, 1], s=10, color=col, marker="x", alpha=0.5)
        if colour in result:
            p = result[colour]["position"]
            ax.add_patch(plt.Circle(p[:2], r, fill=False, color=col, lw=2))
            ax.plot(*p[:2], "+", color=col, ms=12, mew=2)
        if truth and colour in truth:
            ax.add_patch(plt.Circle(truth[colour][:2], r, fill=False, color="k", ls="--", lw=1))
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("cups from above: dots = per frame, x = rejected,\nsolid = fused, dashed = truth")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scan_dir", help="scan folder (contains tum/) or the tum folder itself")
    ap.add_argument("--poses", help="camera trajectory, TUM format, in base_link (default: tum/groundtruth.txt; "
                                     "align a SLAM trajectory first with tools/align_traj.py)")
    ap.add_argument("--out", help="output folder (default: <scan_dir>/cups)")
    ap.add_argument("--require-all", action="store_true", help="only use frames in which all three cups are found")
    ap.add_argument("--stride", type=int, default=1, help="use every N-th frame")
    ap.add_argument("--debug", type=int, default=8, help="number of frames to draw detections on")
    ap.add_argument("--truth", default="sim", help="'sim' (start positions in the sim world), a JSON file "
                    "{colour: [x, y, z]}, or 'none'")
    ap.add_argument("--roi", default="0.10,0.75,-0.40,0.40",
                    help="xmin,xmax,ymin,ymax in the pose frame where cups may be, or 'none'")
    # cup model
    ap.add_argument("--cup-radius", type=float, default=0.035)
    ap.add_argument("--cup-height", type=float, default=0.10)
    # segmentation
    ap.add_argument("--min-depth", type=float, default=0.10)
    ap.add_argument("--max-depth", type=float, default=1.50)
    ap.add_argument("--plane-thresh", type=float, default=0.005, help="RANSAC inlier distance (m)")
    ap.add_argument("--min-height", type=float, default=0.012, help="ignore points lower than this above the table")
    ap.add_argument("--height-margin", type=float, default=0.03)
    ap.add_argument("--edge-jump", type=float, default=0.02, help="depth step that separates regions (m)")
    ap.add_argument("--min-pixels", type=int, default=150)
    ap.add_argument("--color-margin", type=int, default=40, help="dominant channel must beat the next by this")
    # centre estimate and fusion
    ap.add_argument("--top-band", type=float, default=0.012, help="points this close to the cup top are 'top face'")
    ap.add_argument("--min-points", type=int, default=80)
    ap.add_argument("--extent-margin", type=float, default=0.04)
    ap.add_argument("--max-fit-rms", type=float, default=0.006)
    ap.add_argument("--gate", type=float, default=0.03, help="drop estimates farther than this from the median (m)")
    ap.add_argument("--max-pose-gap", type=float, default=0.1, help="max gap between poses to interpolate (s)")
    args = ap.parse_args()

    tum = args.scan_dir if os.path.exists(os.path.join(args.scan_dir, "associations.txt")) \
        else os.path.join(args.scan_dir, "tum")
    scan = os.path.dirname(os.path.abspath(tum))
    out = args.out or os.path.join(scan, "cups")
    os.makedirs(os.path.join(out, "debug"), exist_ok=True)
    roi = None if args.roi == "none" else [float(v) for v in args.roi.split(",")]
    truth = SIM_TRUTH if args.truth == "sim" else None if args.truth == "none" else json.load(open(args.truth))

    K, factor = load_camera(tum)
    frames = load_frames(tum)[:: args.stride]
    if not frames:
        raise SystemExit(f"no frames in {tum}/associations.txt: is the export empty?")
    traj = Trajectory(args.poses or os.path.join(tum, "groundtruth.txt"), args.max_pose_gap)
    rays = pixel_rays(K, read_depth(frames[0][2], factor).shape)
    rng = np.random.default_rng(0)

    n, d, frac = fit_table_plane(frames, traj, rays, factor, args, rng)
    plane, basis = (n, d), plane_basis(n, d)
    print(f"table plane: normal {np.round(n, 3)}, offset {d:.4f} m, {100 * frac:.0f}% of sampled points"
          f"  (with base_link poses expect normal ~[0 0 1], offset ~0)")

    debug_at = set(np.linspace(0, len(frames) - 1, args.debug).astype(int)) if args.debug > 0 else set()
    detections, n_posed, n_all = [], 0, 0
    for i, (t, rgb_path, depth_path) in enumerate(frames):
        pose = traj.at(t)
        if pose is None:
            continue
        n_posed += 1
        R, c = pose
        rgb = np.asarray(Image.open(rgb_path).convert("RGB"))
        found = segment(rgb, read_depth(depth_path, factor), R, c, rays, plane, args)
        frame_est = {}
        for colour, (_, P, h) in found.items():
            est = cup_centre(P, h, c, basis, args)
            if est is not None and in_roi(est[0], roi):
                frame_est[colour] = {"t": t, "cup": colour, "pos": est[0].round(5).tolist(), **est[1]}
        if len(frame_est) == len(CUPS):
            n_all += 1
        if i in debug_at:
            save_debug(os.path.join(out, "debug", f"{t:.3f}.png"), rgb, found, frame_est)
        if args.require_all and len(frame_est) < len(CUPS):
            continue
        detections.extend(frame_est.values())

    print(f"{len(frames)} frames, {n_posed} with a pose, {n_all} with all three cups found")
    if n_posed < 0.95 * len(frames):
        gaps = np.diff(traj.t)
        print(f"warning: {len(frames) - n_posed} of {len(frames)} frames have no pose and were skipped. "
              f"Frames span {frames[0][0]:.3f}..{frames[-1][0]:.3f} s, poses {traj.t[0]:.3f}..{traj.t[-1]:.3f} s, "
              f"pose spacing median {np.median(gaps) if len(gaps) else 0:.3f} s, max {gaps.max() if len(gaps) else 0:.3f} s "
              f"(--max-pose-gap {args.max_pose_gap} s). Check the pose stamps and that SLAM gives a pose "
              f"for every frame, not only keyframes.", file=sys.stderr)
    result = {}
    for colour in CUPS:
        est = [e for e in detections if e["cup"] == colour]
        fused = fuse(est, args.gate) if est else None
        if fused is None:
            print(f"  {colour:5s}: not found")
            continue
        if truth and colour in truth:
            err = np.array(fused["position"]) - np.array(truth[colour])
            fused["error_xy_mm"] = round(1000 * float(np.linalg.norm(err[:2])), 1)
            fused["error_3d_mm"] = round(1000 * float(np.linalg.norm(err)), 1)
        result[colour] = fused
        p, s = fused["position"], fused["std"]
        msg = (f"  {colour:5s}: [{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}] m  std [{s[0]*1000:.1f} {s[1]*1000:.1f} "
               f"{s[2]*1000:.1f}] mm  frames {fused['frames_used']} (+{fused['frames_rejected']} rejected)")
        if "error_xy_mm" in fused:
            msg += f"  error xy {fused['error_xy_mm']} mm"
        print(msg)

    with open(os.path.join(out, "cups.json"), "w") as f:
        json.dump({"tum": os.path.abspath(tum), "poses": os.path.abspath(args.poses or os.path.join(tum, "groundtruth.txt")),
                   "frame": "pose frame (base_link for ground truth)", "position_is": "cup axis on the table plane",
                   "table_plane": {"normal": n.round(5).tolist(), "offset": round(float(d), 5)},
                   "frames": len(frames), "frames_all_three": n_all, "cups": result,
                   "truth": truth}, f, indent=2)
    with open(os.path.join(out, "detections.csv"), "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["t", "cup", "x", "y", "z", "method", "points", "fit_rms", "height", "inlier"])
        for e in detections:
            wr.writerow([f"{e['t']:.6f}", e["cup"], *e["pos"], e["method"], e["points"],
                         f"{e['fit_rms']:.5f}", f"{e['height']:.4f}", e.get("inlier", False)])
    save_topdown(os.path.join(out, "topdown.png"), detections, result, truth, args.cup_radius)
    print(f"wrote {out}/cups.json, detections.csv, topdown.png, debug/")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
import argparse
import glob
import os
import shutil

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation, Slerp


SIM_TOPICS = ("/scan_camera/image", "/scan_camera/depth_image", "/scan_camera/camera_info")
REAL_TOPICS = ("/camera/color/image_raw", "/camera/aligned_depth_to_color/image_raw", "/camera/color/camera_info")


def pick_topics(names):
    for t in (SIM_TOPICS, REAL_TOPICS):
        if t[0] in names and t[1] in names:
            return t
    raise SystemExit(f"no known camera topics in bag: {sorted(names)}")


def rgb_array(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    return a[..., ::-1] if m.encoding == "bgr8" else a


def depth_metres(m):
    if m.encoding in ("16UC1", "mono16"):
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width]
        return d.astype(np.float32) / 1000.0
    return np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width]


def associate(rgb, depth, max_dt):
    r = sorted(rgb, key=float)
    d = sorted(depth, key=float)
    dt = np.array([float(k) for k in d])
    cand = []
    for k in r:
        if len(dt) == 0:
            break
        i = int(np.clip(np.searchsorted(dt, float(k)), 1, len(dt) - 1)) if len(dt) > 1 else 0
        for j in {max(i - 1, 0), i}:
            e = abs(dt[j] - float(k))
            if e <= max_dt:
                cand.append((e, k, d[j]))
    used_r, used_d, pairs = set(), set(), []
    for e, k, j in sorted(cand):
        if k not in used_r and j not in used_d:
            used_r.add(k)
            used_d.add(j)
            pairs.append((k, j))
    return sorted(pairs, key=lambda p: float(p[0]))


def write_index(out, rgb, depth, gt_file, max_dt=0.02):
    rgb_k = sorted(rgb, key=float)
    depth_k = sorted(depth, key=float)
    with open(os.path.join(out, "rgb.txt"), "w") as f:
        f.write("# timestamp filename\n")
        f.writelines(f"{k} rgb/{k}.jpg\n" for k in rgb_k)
    with open(os.path.join(out, "depth.txt"), "w") as f:
        f.write("# timestamp filename\n")
        f.writelines(f"{k} depth/{k}.png\n" for k in depth_k)
    pairs = associate(rgb, depth, max_dt)
    with open(os.path.join(out, "associations.txt"), "w") as f:
        f.writelines(f"{a} rgb/{a}.jpg {b} depth/{b}.png\n" for a, b in pairs)

    gt = np.loadtxt(gt_file)
    gt = gt[np.argsort(gt[:, 0], kind="stable")]
    gt = gt[np.unique(gt[:, 0], return_index=True)[1]]
    with open(os.path.join(out, "groundtruth.txt"), "w") as f:
        f.write("# camera optical frame in base_link: timestamp tx ty tz qx qy qz qw\n")
        np.savetxt(f, gt, fmt="%.6f")
    ts = np.array([float(a) for a, _ in pairs])
    ts = ts[(ts >= gt[0, 0]) & (ts <= gt[-1, 0])]
    pos = np.stack([np.interp(ts, gt[:, 0], gt[:, i]) for i in (1, 2, 3)], 1)
    quat = Slerp(gt[:, 0], Rotation.from_quat(gt[:, 4:8]))(ts).as_quat()
    with open(os.path.join(out, "groundtruth_frames.txt"), "w") as f:
        f.write("# ground truth interpolated to each frame time: timestamp tx ty tz qx qy qz qw\n")
        for t, p, q in zip(ts, pos, quat):
            f.write(f"{t:.6f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}\n")
    return len(pairs)


def reindex(scan):
    out = os.path.join(scan, "tum")
    rgb = {f[:-4]: 0 for f in os.listdir(os.path.join(out, "rgb"))}
    depth = {f[:-4]: 0 for f in os.listdir(os.path.join(out, "depth"))}
    gt_file = sorted(glob.glob(os.path.join(scan, "*_camera_gt.tum")))[-1]
    n = write_index(out, rgb, depth, gt_file)
    print(f"reindexed {n} pairs in {out}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scan_dir")
    ap.add_argument("--rate", type=float, default=0.0, help="frames per second to keep (0 = all)")
    ap.add_argument("--max-dt", type=float, default=0.02, help="max rgb-depth time gap for a pair (s)")
    ap.add_argument("--reindex", action="store_true", help="rebuild the lists from an existing tum folder")
    a = ap.parse_args()
    scan = os.path.expanduser(a.scan_dir)
    if a.reindex:
        reindex(scan)
        return

    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo
    from sensor_msgs.msg import Image as ImageMsg

    out = os.path.join(scan, "tum")
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(os.path.join(out, "rgb"))
    os.makedirs(os.path.join(out, "depth"))

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=os.path.join(scan, "bag"), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    rgb_topic, depth_topic, info_topic = pick_topics({t.name for t in reader.get_all_topics_and_types()})
    reader.set_filter(rosbag2_py.StorageFilter(topics=[rgb_topic, depth_topic, info_topic]))

    gt_file = sorted(glob.glob(os.path.join(scan, "*_camera_gt.tum")))[-1]
    gt_t = np.loadtxt(gt_file)[:, 0]
    t_lo, t_hi = gt_t[0], gt_t[-1]

    rgb, depth, info, last_kept = {}, {}, None, {}
    min_dt = 1.0 / a.rate if a.rate > 0 else 0.0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == info_topic:
            info = info or deserialize_message(data, CameraInfo)
            continue
        m = deserialize_message(data, ImageMsg)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t < t_lo or t > t_hi:
            continue
        if t - last_kept.get(topic, -1e9) < min_dt - 1e-6:
            continue
        last_kept[topic] = t
        name = f"{t:.6f}"
        if topic == rgb_topic:
            Image.fromarray(rgb_array(m)).save(os.path.join(out, "rgb", name + ".jpg"), quality=92)
            rgb[name] = t
        else:
            d = depth_metres(m)
            d16 = np.where(np.isfinite(d) & (d > 0), np.clip(d * 5000.0, 0, 65535), 0).astype(np.uint16)
            Image.fromarray(d16).save(os.path.join(out, "depth", name + ".png"))
            depth[name] = t

    n_pairs = write_index(out, rgb, depth, gt_file, a.max_dt)

    if info is not None:
        k = info.k
        with open(os.path.join(out, "camera.yaml"), "w") as f:
            f.write(f"# from {info_topic} (frame {info.header.frame_id})\n"
                    f"width: {info.width}\nheight: {info.height}\n"
                    f"fx: {k[0]:.4f}\nfy: {k[4]:.4f}\ncx: {k[2]:.4f}\ncy: {k[5]:.4f}\n"
                    f"depth_factor: 5000.0\n")
    print(f"wrote {len(rgb)} rgb, {len(depth)} depth, {n_pairs} pairs to {out}")


if __name__ == "__main__":
    main()

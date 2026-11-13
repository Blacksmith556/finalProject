#!/usr/bin/env python3
import argparse
import glob
import os
import shutil

import numpy as np
import rosbag2_py
from PIL import Image
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image as ImageMsg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scan_dir")
    ap.add_argument("--rate", type=float, default=5.0, help="frames per second to keep (0 = all)")
    a = ap.parse_args()
    scan = os.path.expanduser(a.scan_dir)
    out = os.path.join(scan, "tum")
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(os.path.join(out, "rgb"))
    os.makedirs(os.path.join(out, "depth"))

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=os.path.join(scan, "bag"), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(
        topics=["/scan_camera/image", "/scan_camera/depth_image", "/scan_camera/camera_info"]))

    gt_file = sorted(glob.glob(os.path.join(scan, "*_camera_gt.tum")))[-1]
    gt_t = np.loadtxt(gt_file)[:, 0]
    t_lo, t_hi = gt_t[0], gt_t[-1]

    rgb, depth, info, last_kept = {}, {}, None, {}
    min_dt = 1.0 / a.rate if a.rate > 0 else 0.0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == "/scan_camera/camera_info":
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
        if topic == "/scan_camera/image":
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            Image.fromarray(img).save(os.path.join(out, "rgb", name + ".jpg"), quality=92)
            rgb[name] = t
        else:
            d = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
            d16 = np.where(np.isfinite(d) & (d > 0), np.clip(d * 5000.0, 0, 65535), 0).astype(np.uint16)
            Image.fromarray(d16).save(os.path.join(out, "depth", name + ".png"))
            depth[name] = t

    with open(os.path.join(out, "rgb.txt"), "w") as f:
        f.write("# timestamp filename\n")
        f.writelines(f"{k} rgb/{k}.jpg\n" for k in sorted(rgb))
    with open(os.path.join(out, "depth.txt"), "w") as f:
        f.write("# timestamp filename\n")
        f.writelines(f"{k} depth/{k}.png\n" for k in sorted(depth))
    both = sorted(set(rgb) & set(depth))
    with open(os.path.join(out, "associations.txt"), "w") as f:
        f.writelines(f"{k} rgb/{k}.jpg {k} depth/{k}.png\n" for k in both)

    with open(gt_file) as src, open(os.path.join(out, "groundtruth.txt"), "w") as f:
        f.write("# camera optical frame in base_link: timestamp tx ty tz qx qy qz qw\n")
        f.write(src.read())

    if info is not None:
        k = info.k
        with open(os.path.join(out, "camera.yaml"), "w") as f:
            f.write(f"# from /scan_camera/camera_info (frame {info.header.frame_id})\n"
                    f"width: {info.width}\nheight: {info.height}\n"
                    f"fx: {k[0]:.4f}\nfy: {k[4]:.4f}\ncx: {k[2]:.4f}\ncy: {k[5]:.4f}\n"
                    f"depth_factor: 5000.0\n")
    print(f"wrote {len(rgb)} rgb, {len(depth)} depth, {len(both)} pairs to {out}")


if __name__ == "__main__":
    main()

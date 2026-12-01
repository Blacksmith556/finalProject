#!/usr/bin/env python3
import csv
import glob
import os
import sys

import numpy as np
import rosbag2_py
from PIL import Image, ImageDraw
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image as ImageMsg


def read_images(bag_dir, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    out = {t: [] for t in topics}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, ImageMsg)
        out[topic].append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg))
    return out


def to_array(msg):
    if msg.encoding in ("rgb8", "bgr8"):
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        return a[..., ::-1] if msg.encoding == "bgr8" else a
    if msg.encoding == "32FC1":
        return np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
    raise ValueError(msg.encoding)


def depth_to_rgb(d, lo=0.15, hi=1.2):
    valid = np.isfinite(d) & (d > lo) & (d < hi)
    x = np.clip((np.nan_to_num(d) - lo) / (hi - lo), 0, 1)
    rgb = np.stack([235 - 200 * x, 240 - 150 * x, 250 - 60 * x], -1).astype(np.uint8)
    rgb[~valid] = (128, 128, 128)
    return rgb, float(valid.mean())


def main(scan_dir):
    bag_dir = os.path.join(scan_dir, "bag")
    caps = list(csv.DictReader(open(glob.glob(os.path.join(scan_dir, "*_captures.csv"))[-1])))
    imgs = read_images(bag_dir, ["/scan_camera/image", "/scan_camera/depth_image"])
    rgb_t = np.array([t for t, _ in imgs["/scan_camera/image"]])
    dep_t = np.array([t for t, _ in imgs["/scan_camera/depth_image"]])
    print(f"{len(rgb_t)} RGB and {len(dep_t)} depth frames")
    os.makedirs(os.path.join(scan_dir, "views"), exist_ok=True)

    tiles = []
    for c in caps:
        mid = 0.5 * (float(c["start_stamp"]) + float(c["end_stamp"]))
        rgb = to_array(imgs["/scan_camera/image"][int(np.argmin(np.abs(rgb_t - mid)))][1])
        dep, valid = depth_to_rgb(to_array(imgs["/scan_camera/depth_image"][int(np.argmin(np.abs(dep_t - mid)))][1]))
        dt = float(np.min(np.abs(rgb_t - mid)))
        print(f"view {c['view']}: frame {dt*1000:.0f} ms from pause centre, valid depth {100*valid:.0f}%")
        Image.fromarray(rgb).save(os.path.join(scan_dir, "views", f"view{c['view']}_rgb.png"))
        Image.fromarray(dep).save(os.path.join(scan_dir, "views", f"view{c['view']}_depth.png"))
        tiles.append((c["view"], rgb, dep))

    w, h = 320, 180
    sheet = Image.new("RGB", (2 * w + 10, len(tiles) * (h + 24) + 6), "white")
    d = ImageDraw.Draw(sheet)
    for i, (v, rgb, dep) in enumerate(tiles):
        y = 6 + i * (h + 24)
        d.text((4, y), f"view {v}: RGB / depth", fill=(30, 30, 30))
        sheet.paste(Image.fromarray(rgb).resize((w, h)), (0, y + 16))
        sheet.paste(Image.fromarray(dep).resize((w, h)), (w + 10, y + 16))
    sheet.save(os.path.join(scan_dir, "views.png"))

    j = list(csv.DictReader(open(glob.glob(os.path.join(scan_dir, "*_joints.csv"))[-1])))
    t = np.array([float(r["stamp"]) for r in j])
    e = np.array([float(r["tf_err_mm"]) for r in j])
    still = np.zeros(len(t), bool)
    for c in caps:
        still |= (t > float(c["start_stamp"]) + 0.1) & (t < float(c["end_stamp"]))
    if np.isfinite(e[still]).any():
        print(f"camera pose FK vs simulated camera TF while still: max {np.nanmax(e[still]):.2f} mm")
    print("wrote", os.path.join(scan_dir, "views.png"))


if __name__ == "__main__":
    main(os.path.expanduser(sys.argv[1]))

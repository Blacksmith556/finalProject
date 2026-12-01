#!/usr/bin/env python3
import argparse
import json
import os
import sys

import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from kinova_scan_paths import evaluate as ev
from kinova_scan_paths import kinematics as kin
from kinova_scan_paths import scan_paths as sp

COLORS = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4"]
INK, INK2, GRID = "#222222", "#5f5e5a", "#d9d8d2"


def rot_to_quat(r):
    w = np.sqrt(max(0.0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2, r[2, 1] - r[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2, r[0, 2] - r[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2, r[1, 0] - r[0, 1])
    return [float(x), float(y), float(z), float(w)]


def write_path_yaml(name, res, setup, out_dir):
    wps = []
    for q, t, tf in zip(res["joints"], res["times"], res["camera_tfs"]):
        wps.append({
            "positions": [round(float(v), 5) for v in q],
            "time_from_start": round(float(t), 3),
            "camera_position": [round(float(v), 4) for v in tf[:3, 3]],
            "camera_quat_xyzw": [round(v, 5) for v in rot_to_quat(tf[:3, :3])],
        })
    doc = {
        "name": name,
        "description": sp.PATH_INFO[name],
        "joint_names": kin.JOINT_NAMES,
        "ready_positions": [float(v) for v in ev.READY_Q],
        "dwell_s": setup["motion"]["dwell_s"],
        "camera_mount_xyz": setup["camera"]["mount_xyz"],
        "camera_mount_rpy": setup["camera"]["mount_rpy"],
        "waypoints": wps,
    }
    with open(os.path.join(out_dir, f"{name}.yaml"), "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False, default_flow_style=None)


def plot_paths(results, setup, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2})
    fig = plt.figure(figsize=(15, 3.9))
    (x0, x1), (y0, y1) = setup["table"]["workspace_x"], setup["table"]["workspace_y"]
    for k, (name, res) in enumerate(results.items()):
        ax = fig.add_subplot(1, 5, k + 1, projection="3d")
        ax.plot([x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0], 0, color=INK2, lw=1)
        for ob in setup["objects"]:
            th = np.linspace(0, 2 * np.pi, 30)
            cx, cy = ob["center"]
            for z in (0, ob["height"]):
                ax.plot(cx + ob["radius"] * np.cos(th), cy + ob["radius"] * np.sin(th), z,
                        color=INK2, lw=0.8)
            for th0 in (np.pi / 4, 5 * np.pi / 4):
                ax.plot([cx + ob["radius"] * np.cos(th0)] * 2, [cy + ob["radius"] * np.sin(th0)] * 2,
                        [0, ob["height"]], color=INK2, lw=0.8)
        ax.scatter([0], [0], [0], marker="s", s=40, color=INK)
        ax.text(0, 0, -0.06, "base", fontsize=7, color=INK2, ha="center")
        p = np.array([T[:3, 3] for T in res["camera_tfs"]])
        d = np.array([T[:3, 2] for T in res["camera_tfs"]])
        c = COLORS[k]
        ax.plot(p[:, 0], p[:, 1], p[:, 2], color=c, lw=2)
        ax.scatter(p[:, 0], p[:, 1], p[:, 2], color=c, s=28, edgecolor="white", linewidth=1, depthshade=False)
        ax.quiver(p[:, 0], p[:, 1], p[:, 2], d[:, 0], d[:, 1], d[:, 2], length=0.12, color=c, lw=1,
                  arrow_length_ratio=0.25)
        if np.ptp(p, axis=0).max() < 1e-3:
            ax.text(p[0, 0], p[0, 1], p[0, 2] + 0.025, f"1-{len(p)}", fontsize=7, color=INK)
        else:
            for i, pi in enumerate(p):
                ax.text(pi[0], pi[1], pi[2] + 0.025, str(i + 1), fontsize=7, color=INK)
        m = res["metrics"]
        ax.set_title(f"{name.replace('_', ' ')}\n{m['n_viewpoints']} views · {m['scan_time_s']:.0f} s scan",
                     fontsize=9, color=INK)
        ax.set_xlim(0, 0.6), ax.set_ylim(-0.3, 0.3), ax.set_zlim(0, 0.5)
        ax.set_box_aspect((0.6, 0.6, 0.5))
        ax.view_init(elev=24, azim=-135)
        ax.set_xlabel("x (m)", labelpad=-6), ax.set_ylabel("y (m)", labelpad=-6), ax.set_zlabel("z (m)", labelpad=-6)
        ax.tick_params(labelsize=6, pad=-2)
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.set_facecolor("white")
            axis._axinfo["grid"]["color"] = GRID
    fig.suptitle("Candidate wrist-camera scan paths for the Kinova Gen3 Lite (arrows = camera viewing direction, numbers = order)",
                 fontsize=10, color=INK, y=0.99)
    fig.tight_layout()
    fig.savefig(path, dpi=170, facecolor="white")
    plt.close(fig)


def plot_tradeoff(results, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(6.2, 4.2))
    offsets = {"P1_raster": (8, -4), "P2_arc": (8, 4), "P3_dome": (-8, -14),
               "P4_sweep": (8, -12), "P5_pan": (8, 2)}
    for k, (name, res) in enumerate(results.items()):
        m = res["metrics"]
        x, y = m["scan_time_s"], m["object_multiview_pct"]
        ax.scatter(x, y, s=70, color=COLORS[k], edgecolor="white", linewidth=2, zorder=3)
        dx, dy = offsets.get(name, (8, 2))
        ax.annotate(name.replace("_", " "), (x, y), xytext=(dx, dy), textcoords="offset points",
                    fontsize=9, color=INK, ha="right" if dx < 0 else "left")
    ax.set_xlabel("Scan time, first to last capture (s)")
    ax.set_ylabel("Object surface seen from 2+ angles (%)")
    ax.set_title("Coverage vs. time: up and to the left is better", fontsize=10, color=INK, loc="left")
    ax.set_xlim(0, None), ax.set_ylim(0, 100)
    ax.grid(color=GRID, lw=0.6), ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2)
    fig.tight_layout()
    fig.savefig(path, dpi=170, facecolor="white")
    plt.close(fig)


COLUMNS = [
    ("reachable", "Reachable views", "{}"),
    ("scan_time_s", "Scan time (s)", "{:.1f}"),
    ("total_time_s", "Total incl. return (s)", "{:.1f}"),
    ("table_coverage_pct", "Table coverage (%)", "{:.0f}"),
    ("object_coverage_pct", "Object surface seen (%)", "{:.0f}"),
    ("object_multiview_pct", "Object seen from 2+ angles (%)", "{:.0f}"),
    ("camera_path_m", "Camera travel (m)", "{:.2f}"),
    ("view_direction_change_deg", "View direction change (deg)", "{:.0f}"),
    ("min_clearance_cm", "Min table clearance (cm)", "{:.1f}"),
    ("min_joint_margin_deg", "Min joint-limit margin (deg)", "{:.0f}"),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--setup", default=os.path.join(ROOT, "config", "scan_setup.yaml"))
    args = ap.parse_args()
    setup = yaml.safe_load(open(args.setup))

    paths_dir = os.path.join(ROOT, "config", "paths")
    res_dir = os.path.join(ROOT, "results")
    os.makedirs(paths_dir, exist_ok=True)
    os.makedirs(res_dir, exist_ok=True)

    results = {}
    for name, vps in sp.build_all(setup).items():
        res = ev.evaluate_path(vps, setup)
        results[name] = res
        write_path_yaml(name, res, setup, paths_dir)
        m = res["metrics"]
        print(f"{name:10s} reachable {m['reachable']}/{m['n_viewpoints']}  scan {m['scan_time_s']:5.1f}s  "
              f"table {m['table_coverage_pct']:5.1f}%  objects {m['object_coverage_pct']:5.1f}%  "
              f"multi-view {m['object_multiview_pct']:5.1f}%")

    with open(os.path.join(res_dir, "summary.json"), "w") as f:
        json.dump({n: r["metrics"] for n, r in results.items()}, f, indent=2)
    lines = ["| Path | " + " | ".join(c[1] for c in COLUMNS) + " |",
             "|---|" + "---|" * len(COLUMNS)]
    for n, r in results.items():
        m = r["metrics"]
        cells = [f"{m['reachable']}/{m['n_viewpoints']}" if k == "reachable" else fmt.format(m[k])
                 for k, _, fmt in COLUMNS]
        lines.append(f"| {n} | " + " | ".join(cells) + " |")
    with open(os.path.join(res_dir, "summary.md"), "w") as f:
        f.write("\n".join(lines) + "\n")

    plot_paths(results, setup, os.path.join(res_dir, "scan_paths_3d.png"))
    plot_tradeoff(results, os.path.join(res_dir, "coverage_vs_time.png"))
    print("wrote config/paths/*.yaml, results/summary.{json,md}, results/*.png")


if __name__ == "__main__":
    main()

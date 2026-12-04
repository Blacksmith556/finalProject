#!/usr/bin/env python3
import argparse
import json
import math
import shlex
import subprocess

CUP_ORDER = ("red", "green", "blue")
SAFE_ROI = (0.10, 0.75, -0.40, 0.40)


def load_targets(path, selected, allow_outside_roi):
    with open(path, encoding="utf-8") as stream:
        data = json.load(stream)

    frame = str(data.get("frame", ""))
    if "base_link" not in frame:
        raise SystemExit(
            f"Expected cup positions in base_link, but file says: {frame!r}"
        )

    results = data.get("cups", {})
    targets = []

    for cup in selected:
        if cup not in results:
            raise SystemExit(f"Cup {cup!r} is missing from {path}")

        position = results[cup].get("position", [])
        if len(position) < 2:
            raise SystemExit(f"Cup {cup!r} has an invalid position")

        x = float(position[0])
        y = float(position[1])

        if not math.isfinite(x) or not math.isfinite(y):
            raise SystemExit(f"Cup {cup!r} has a non-finite position")

        xmin, xmax, ymin, ymax = SAFE_ROI
        inside = xmin <= x <= xmax and ymin <= y <= ymax

        if not inside and not allow_outside_roi:
            raise SystemExit(
                f"Cup {cup!r} position ({x:.4f}, {y:.4f}) is outside "
                f"the safe ROI {SAFE_ROI}. Check alignment first."
            )

        targets.append((cup, x, y))

    return frame, targets


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Read base_link cup positions from cups.json and invoke "
            "grasp_executor for the selected cups."
        )
    )
    parser.add_argument("cups_json", help="Path to locate_cups.py cups.json")
    parser.add_argument(
        "--cup",
        action="append",
        choices=CUP_ORDER,
        dest="cups",
        help="Cup to process; repeat for multiple cups. Default: all three.",
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Actually run the grasp cycles. Without this flag, only print commands.",
    )
    parser.add_argument(
        "--real",
        action="store_true",
        help="Use the physical gripper instead of simulated attach/detach.",
    )
    parser.add_argument(
        "--confirm-real",
        action="store_true",
        help="Required with --real --execute after checking the robot and E-stop.",
    )
    parser.add_argument(
        "--allow-outside-roi",
        action="store_true",
        help="Allow coordinates outside the normal table ROI.",
    )
    args = parser.parse_args()

    if args.real and args.execute and not args.confirm_real:
        parser.error(
            "--real --execute also requires --confirm-real after checking "
            "the workspace, speed setting, and E-stop"
        )

    selected = args.cups or list(CUP_ORDER)
    frame, targets = load_targets(
        args.cups_json,
        selected,
        args.allow_outside_roi,
    )

    print(f"Coordinate frame: {frame}")
    print("Mode:", "real robot" if args.real else "simulation")

    for cup, x, y in targets:
        command = [
            "ros2",
            "run",
            "kinova_scan_paths",
            "grasp_executor",
            "--ros-args",
            "-p",
            f"cup:={cup}",
            "-p",
            f"x:={x:.6f}",
            "-p",
            f"y:={y:.6f}",
            "-p",
            f"use_sim_attach:={str(not args.real).lower()}",
        ]

        print(f"\n{cup}: x={x:.4f}, y={y:.4f}")
        print(shlex.join(command))

        if args.execute:
            subprocess.run(command, check=True)

    if not args.execute:
        print("\nDry run only. Add --execute after reviewing the targets.")


if __name__ == "__main__":
    main()

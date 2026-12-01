# kinova_scan_paths

Scan planning for the wrist camera on the Kinova Gen3 Lite (ME 555 final project, Team 5, Part 2).
It designs camera scan paths over the tabletop, runs them in Gazebo with a simulated RGB-D camera,
and records images, depth and the true camera trajectory for SLAM and detection.

## The five scan paths

| Path | Idea | Views | Scan time | Table covered | Cup surface seen | Cup seen from 2+ angles |
|---|---|---|---|---|---|---|
| P1_raster | top-down grid, 40 cm high | 6 | 23 s | 100% | 46% | 18% |
| P2_arc | arc around the workspace, 45° elevation | 7 | 27 s | 92% | 49% | 36% |
| P3_dome | two rings, 35° and 65° elevation | 7 | 35 s | 98% | 60% | 47% |
| P4_sweep | one straight oblique pass, left to right | 5 | 19 s | 100% | 58% | 42% |
| P5_pan | camera stays put, only rotates | 5 | 14 s | 100% | 32% | 0% |

Offline estimates (`tools/design_paths.py`): field of view + range + facing angle, no occlusion.
They are not SLAM accuracy; that comes from running SLAM on the recorded data.
All views are reachable, at least 9° from every joint limit and 5.5 cm above the table.

## Quick start (ROS2 Jazzy + Gazebo Harmonic)

Put this package next to `Kinovarobotics/ros2_kortex` (only `kortex_description` is needed) and build:

```bash
cd ~/ws && colcon build --packages-select kinova_scan_paths && source install/setup.bash
```

Needs: `ros_gz_sim ros_gz_bridge gz_ros2_control ros2_controllers xacro robot_state_publisher rosbag2_storage_mcap`.

```bash
# 1. simulation: arm + wrist camera + table with 3 cups (headless:=true for no window)
ros2 launch kinova_scan_paths scan_sim.launch.py

# 2. run a path and record a bag (stops by itself when the path ends)
ros2 launch kinova_scan_paths scan_and_record.launch.py path:=P4_sweep out_dir:=~/scan_data

# 3. check what the camera saw at each view, and export for SLAM
python3 tools/bag_snapshots.py ~/scan_data/P4_sweep     # -> views.png
python3 tools/bag_to_tum.py ~/scan_data/P4_sweep        # -> tum/ (TUM RGB-D format)
```

## Real robot

Start the arm driver and the course camera package (D435i), then run a path with `robot:=real`:

```bash
ros2 launch kortex_bringup gen3_lite.launch.py robot_ip:=<ip>
# start the D435i with the course camera package (publishes the camera topics and its TF)
ros2 launch kinova_scan_paths scan_and_record.launch.py robot:=real path:=P4_sweep speed:=0.5 out_dir:=~/scan_data
python3 tools/bag_snapshots.py ~/scan_data/P4_sweep
python3 tools/bag_to_tum.py ~/scan_data/P4_sweep
```

With `robot:=real` it records `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw`
(16UC1, mm) and `/camera/color/camera_info`, and does not use sim time.
If the topics or frame have other names, add `rgb:=... depth:=... info:=... camera_frame:=...`.

At the start it reads the camera mount from TF (`end_effector_link` -> `camera_color_optical_frame`),
prints it, and uses it for the ground truth. If it is more than 2 cm or 10° from the design it prints a
warning: put the printed xyz/rpy into `config/scan_setup.yaml`, run `python3 tools/design_paths.py` and rebuild,
so the views point where they should. If that TF is missing, the run stops before the arm moves.

Ground truth on the real robot is FK from the joint encoders plus this mount, so its accuracy is the
accuracy of the mount calibration. The export tools find the camera topics by themselves and pair
each color frame with the closest depth frame (within 20 ms, `--max-dt`).

First run: `speed:=0.5`, hand on the e-stop, and check the arm stays above the table at every view.
To only move the arm without recording: `ros2 launch kinova_scan_paths scan_path.launch.py path:=P4_sweep speed:=0.5`.

## Camera topics and frames (simulation)

| Topic | Type |
|---|---|
| `/scan_camera/image` | RGB, 640×360, 15 Hz |
| `/scan_camera/depth_image` | depth, 32FC1, metres |
| `/scan_camera/camera_info` | fx = fy = 465.6, cx = 320, cy = 180 (69° × 42° FOV, like a D435) |
| `/scan_camera/points` | point cloud (not recorded by default) |

Camera frame: `scan_camera_optical_frame` (z forward, x right, y down). Ground truth is this frame in `base_link`.

## Recorded files (per path)

| File | Content |
|---|---|
| `bag/` | rosbag2 (mcap): RGB, depth, camera_info, joint_states, tf, clock (~1 GB per path) |
| `*_camera_gt.tum` | true camera trajectory, `t x y z qx qy qz qw` (for `evo_ape tum gt.tum slam.tum -a`) |
| `*_captures.csv` | time window of each view pause |
| `*_joints.csv` | joint angles over time |
| `views.png` | RGB + depth at every view |
| `tum/` | TUM RGB-D export: `rgb/`, `depth/` (16-bit, ×5000), `associations.txt`, `groundtruth.txt`, `camera.yaml` |

## Camera mount (needs the real value)

`config/scan_setup.yaml → camera.mount_xyz / mount_rpy` is used by the path design, the
simulation and the ground truth. Current guess: 6 cm to the side and 3 cm behind the end-effector,
tilted 20° away from the gripper. Without the tilt the gripper covers the lower middle of the
image; with it only the gripper tip shows at the bottom edge (about 2% of the image).
After the real camera is mounted and calibrated, update these two lines and run
`python3 tools/design_paths.py`, then rebuild.

## Layout

```
config/scan_setup.yaml           table, cups, camera mount + FOV, speed
config/paths/P*.yaml             joint waypoints for each path (generated)
kinova_scan_paths/               kinematics, path generators, evaluation, ROS2 executor node
launch/scan_sim.launch.py        Gazebo simulation
launch/scan_and_record.launch.py run a path + record (robot:=sim | real)
launch/scan_path.launch.py       run a path only (real robot)
sim/                             world, robot+camera xacro, controllers, textures
tools/                           design_paths, bag_snapshots, bag_to_tum, fake_controller
results/                         path figures and metrics
```

## Tested (ROS2 Jazzy, Gazebo Harmonic 8, software rendering)

- Kinematics match Kinova's `gen3_lite.urdf` to 1e-15 m.
- All 5 paths run in Gazebo; at every view the camera is within 0.07 mm and 0.01° of the design.
- Ground truth equals the simulated camera frame from TF while the arm is still (0.00 mm).
- Data consistency: projecting the cups with the ground-truth pose lands on the right cup in 98% of frames (P4).
- Real-robot mode tested with a fake arm and a fake D435i (topics, mm depth, TF mount lookup, export). Not yet tested on the real arm or on Humble.

## Notes

- `kortex_description` on ros2_kortex main has a bug in `kortex_robot.xacro` for the Gen3 Lite,
  so `sim/urdf/gen3_lite_scan.urdf.xacro` loads the arm and gripper macros directly.
- Camera roll is left free in the path design, so image orientation changes between views.
  This does not matter for SLAM; it can be fixed later if detection needs upright images.

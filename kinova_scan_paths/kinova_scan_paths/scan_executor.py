from __future__ import annotations

import csv
import os
import time

import numpy as np
import rclpy
import yaml
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from . import kinematics as kin
from .evaluate import segment_time

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    get_package_share_directory = None


def _duration(t: float) -> Duration:
    sec = int(t)
    return Duration(sec=sec, nanosec=int(round((t - sec) * 1e9)))


def _quat(r: np.ndarray):
    w = np.sqrt(max(0.0, 1 + np.trace(r))) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2, r[2, 1] - r[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2, r[0, 2] - r[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2, r[1, 0] - r[0, 1])
    return x, y, z, w


def resolve_path_file(path: str) -> str:
    if os.path.isfile(path):
        return path
    candidates = [os.path.join(os.path.dirname(__file__), "..", "config", "paths", f"{path}.yaml")]
    if get_package_share_directory is not None:
        try:
            share = get_package_share_directory("kinova_scan_paths")
            candidates.insert(0, os.path.join(share, "config", "paths", f"{path}.yaml"))
        except Exception:
            pass
    for c in candidates:
        if os.path.isfile(c):
            return os.path.abspath(c)
    raise FileNotFoundError(f"scan path '{path}' not found (tried {candidates})")


def build_trajectory(doc: dict, q_now: np.ndarray, speed: float, vel_scale: float, acc_scale: float):
    ready = np.array(doc["ready_positions"])
    dwell = float(doc["dwell_s"]) / speed
    pts, captures = [], []
    t = max(segment_time(q_now, ready, vel_scale, acc_scale), 1.0) / speed
    pts.append((ready, t))
    q_prev = ready
    for i, wp in enumerate(doc["waypoints"]):
        q = np.array(wp["positions"])
        t += max(segment_time(q_prev, q, vel_scale, acc_scale), 0.5) / speed
        pts.append((q, t))
        captures.append((i + 1, t, t + dwell))
        t += dwell
        pts.append((q, t))
        q_prev = q
    t += max(segment_time(q_prev, ready, vel_scale, acc_scale), 0.5) / speed
    pts.append((ready, t))
    return pts, captures


class ScanExecutor(Node):
    def __init__(self):
        super().__init__("scan_executor")
        self.declare_parameter("path", "P4_sweep")
        self.declare_parameter("controller_action", "/joint_trajectory_controller/follow_joint_trajectory")
        self.declare_parameter("speed", 1.0)
        self.declare_parameter("velocity_scaling", 0.3)
        self.declare_parameter("acceleration_scaling", 0.3)
        self.declare_parameter("log_dir", os.path.expanduser("~/scan_logs"))
        self.declare_parameter("log_rate_hz", 30.0)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("ee_frame", "end_effector_link")
        self.declare_parameter("use_tf_check", True)
        self.declare_parameter("tf_camera_frame", "")
        self.declare_parameter("mount_from_tf", False)

        self.path_file = resolve_path_file(self.get_parameter("path").value)
        with open(self.path_file) as f:
            self.doc = yaml.safe_load(f)
        self.t_ee_cam = kin.make_tf(self.doc["camera_mount_xyz"], self.doc["camera_mount_rpy"])
        self.joint_names = self.doc["joint_names"]

        self.q_now = None
        self.create_subscription(JointState, "/joint_states", self._on_joints, 50)
        self.client = ActionClient(self, FollowJointTrajectory, self.get_parameter("controller_action").value)

        self.tf_buffer = None
        if self.get_parameter("use_tf_check").value:
            try:
                from tf2_ros import Buffer, TransformListener
                self.tf_buffer = Buffer()
                self._tf_listener = TransformListener(self.tf_buffer, self)
            except ImportError:
                self.get_logger().warn("tf2_ros not available, skipping TF cross-check")

        self.logging = False
        self.rows = []
        self.create_timer(1.0 / self.get_parameter("log_rate_hz").value, self._log_tick)

    def _on_joints(self, msg: JointState):
        idx = {n: i for i, n in enumerate(msg.name)}
        if all(n in idx for n in self.joint_names):
            self.q_now = np.array([msg.position[idx[n]] for n in self.joint_names])
            self.q_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _lookup(self, parent, child):
        tr = self.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
        q = tr.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        t = np.eye(4)
        t[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
        t[:3, 3] = [tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z]
        return t

    def _tf_cam_pos(self):
        if self.tf_buffer is None:
            return None
        cam_frame = self.get_parameter("tf_camera_frame").value
        try:
            t = self._lookup(self.get_parameter("base_frame").value,
                             cam_frame or self.get_parameter("ee_frame").value)
        except Exception:
            return None
        return t[:3, 3] if cam_frame else (t @ self.t_ee_cam)[:3, 3]

    def _mount_from_tf(self) -> bool:
        log = self.get_logger()
        ee = self.get_parameter("ee_frame").value
        cam = self.get_parameter("tf_camera_frame").value
        if self.tf_buffer is None or not cam:
            log.error("mount_from_tf needs tf2_ros and tf_camera_frame")
            return False
        t_tf, t0 = None, time.time()
        while t_tf is None and time.time() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                t_tf = self._lookup(ee, cam)
            except Exception:
                pass
        if t_tf is None:
            log.error(f"no TF from {ee} to {cam} - is the camera mount transform published?")
            return False
        d_pos = np.linalg.norm(t_tf[:3, 3] - self.t_ee_cam[:3, 3]) * 100
        d_rot = np.degrees(np.arccos(np.clip((np.trace(self.t_ee_cam[:3, :3].T @ t_tf[:3, :3]) - 1) / 2, -1, 1)))
        xyz = np.round(t_tf[:3, 3], 4).tolist()
        rpy = np.round(kin.matrix_to_rpy(t_tf[:3, :3]), 4).tolist()
        log.info(f"camera mount from TF: xyz {xyz} rpy {rpy} "
                 f"({d_pos:.1f} cm, {d_rot:.1f} deg from the path design)")
        if d_pos > 2.0 or d_rot > 10.0:
            log.warn("real mount is far from the design; views will be off. Put these values in "
                     "config/scan_setup.yaml and run tools/design_paths.py")
        self.t_ee_cam = t_tf
        return True

    def _log_tick(self):
        if not self.logging or self.q_now is None:
            return
        t_cam = kin.fk(self.q_now) @ self.t_ee_cam
        tf_pos = self._tf_cam_pos()
        tf_err = float(np.linalg.norm(tf_pos - t_cam[:3, 3]) * 1000) if tf_pos is not None else float("nan")
        self.rows.append((self.q_stamp, self.q_now.copy(), t_cam, tf_err))

    def run(self) -> bool:
        log = self.get_logger()
        log.info(f"scan path: {self.doc['name']} - {self.doc['description']} ({len(self.doc['waypoints'])} views)")
        if not self.client.wait_for_server(timeout_sec=20.0):
            log.error("trajectory controller action server not available - is the robot / sim running?")
            return False
        t0 = time.time()
        while self.q_now is None and time.time() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.q_now is None:
            log.error("no /joint_states received")
            return False
        if self.get_parameter("mount_from_tf").value and not self._mount_from_tf():
            return False

        pts, captures = build_trajectory(
            self.doc, self.q_now, float(self.get_parameter("speed").value),
            float(self.get_parameter("velocity_scaling").value),
            float(self.get_parameter("acceleration_scaling").value))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.joint_names)
        for q, t in pts:
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in q]
            p.velocities = [0.0] * len(q)
            p.time_from_start = _duration(t)
            goal.trajectory.points.append(p)
        log.info(f"sending {len(pts)} trajectory points, expected duration {pts[-1][1]:.1f} s")

        t0 = time.time()
        while self.get_clock().now().nanoseconds == 0 and time.time() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.get_clock().now().nanoseconds == 0:
            log.error("clock not running (no /clock with use_sim_time?)")
            return False
        start_clock = self.get_clock().now().nanoseconds * 1e-9 + 0.5
        goal.trajectory.header.stamp = rclpy.time.Time(nanoseconds=int(start_clock * 1e9)).to_msg()

        self.logging = True
        send = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if handle is None or not handle.accepted:
            log.error("trajectory goal rejected")
            self.logging = False
            return False
        res_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        self.logging = False
        code = res_future.result().result.error_code
        ok = code == FollowJointTrajectory.Result.SUCCESSFUL
        (log.info if ok else log.error)(f"trajectory finished, error_code={code}")
        self._write_logs(start_clock, captures)
        return ok

    def _write_logs(self, start_clock, captures):
        log_dir = os.path.expanduser(self.get_parameter("log_dir").value)
        os.makedirs(log_dir, exist_ok=True)
        stem = os.path.join(log_dir, f"{self.doc['name']}_{time.strftime('%Y%m%d_%H%M%S')}")
        with open(stem + "_camera_gt.tum", "w") as f:
            for stamp, _, t_cam, _ in self.rows:
                x, y, z, w = _quat(t_cam[:3, :3])
                p = t_cam[:3, 3]
                f.write(f"{stamp:.6f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} {x:.6f} {y:.6f} {z:.6f} {w:.6f}\n")
        with open(stem + "_joints.csv", "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["stamp"] + self.joint_names + ["tf_err_mm"])
            for stamp, q, _, err in self.rows:
                wr.writerow([f"{stamp:.6f}"] + [f"{v:.6f}" for v in q] + [f"{err:.3f}"])
        with open(stem + "_captures.csv", "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["view", "start_stamp", "end_stamp"])
            for i, a, b in captures:
                wr.writerow([i, f"{start_clock + a:.6f}", f"{start_clock + b:.6f}"])
        errs = np.array([r[3] for r in self.rows])
        msg = f"logged {len(self.rows)} poses -> {stem}_*"
        if np.isfinite(errs).any():
            msg += f" | FK vs TF camera position error: max {np.nanmax(errs):.2f} mm"
        self.get_logger().info(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScanExecutor()
    try:
        ok = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()

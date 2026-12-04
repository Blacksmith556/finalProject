from __future__ import annotations

import subprocess
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from . import kinematics as kin


def _duration(seconds: float) -> Duration:
    sec = int(seconds)
    return Duration(sec=sec, nanosec=int(round((seconds - sec) * 1e9)))


class GraspExecutor(Node):
    def __init__(self):
        super().__init__("grasp_executor")
        self.declare_parameter(
            "controller_action",
            "/joint_trajectory_controller/follow_joint_trajectory",
        )
        self.declare_parameter(
            "gripper_action",
            "/gen3_lite_2f_gripper_controller/gripper_cmd",
        )
        self.declare_parameter("use_sim_attach", True)
        self.declare_parameter("gripper_open", 0.0)
        self.declare_parameter("gripper_closed", 0.7)
        self.declare_parameter("gripper_max_effort", 20.0)
        self.declare_parameter("cup", "red")
        # x=y=0 selects the known pose for the requested cup. Non-zero values
        # can still be supplied for a custom target.
        self.declare_parameter("x", 0.0)
        self.declare_parameter("y", 0.0)
        self.declare_parameter("grasp_z", 0.07)
        # lift_z=0 selects a per-cup safe height.
        self.declare_parameter("lift_z", 0.0)
        self.declare_parameter("move_time", 5.0)
        self.declare_parameter("hold_time", 2.0)

        self.q_now: np.ndarray | None = None
        self.create_subscription(JointState, "/joint_states", self._on_joints, 20)
        self.client = ActionClient(
            self,
            FollowJointTrajectory,
            self.get_parameter("controller_action").value,
        )
        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            self.get_parameter("gripper_action").value,
        )

    def _on_joints(self, msg: JointState) -> None:
        index = {name: i for i, name in enumerate(msg.name)}
        if all(name in index for name in kin.JOINT_NAMES):
            self.q_now = np.array(
                [msg.position[index[name]] for name in kin.JOINT_NAMES], dtype=float
            )

    def _wait_until_ready(self) -> bool:
        if not self.client.wait_for_server(timeout_sec=20.0):
            self.get_logger().error("trajectory action server is unavailable")
            return False

        if (
            not bool(self.get_parameter("use_sim_attach").value)
            and not self.gripper_client.wait_for_server(timeout_sec=20.0)
        ):
            self.get_logger().error("real gripper action server is unavailable")
            return False

        deadline = time.time() + 10.0
        while self.q_now is None and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.q_now is None:
            self.get_logger().error("no /joint_states received")
            return False
        return True

    def _move(self, label: str, q: np.ndarray, seconds: float) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(kin.JOINT_NAMES)
        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in q]
        point.velocities = [0.0] * len(q)
        point.time_from_start = _duration(seconds)
        goal.trajectory.points = [point]

        self.get_logger().info(f"moving to {label}: {np.round(q, 5).tolist()}")
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error(f"{label} goal was rejected")
            return False

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        code = result.result.error_code
        if code != FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().error(f"{label} failed with error_code={code}")
            return False

        tip = (kin.fk(q) @ kin.T_EE_TOOL)[:3, 3]
        self.get_logger().info(
            f"reached {label}; planned tool xyz={np.round(tip, 4).tolist()}"
        )
        return True

    def _gripper(self, label: str, position: float) -> bool:
        if not self.gripper_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("gripper action server is unavailable")
            return False

        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(
            self.get_parameter("gripper_max_effort").value
        )

        self.get_logger().info(
            f"commanding gripper {label}: position={position:.3f}"
        )
        future = self.gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()

        if handle is None or not handle.accepted:
            self.get_logger().error(f"gripper {label} goal was rejected")
            return False

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped_result = result_future.result()
        if wrapped_result is None:
            self.get_logger().error(f"gripper {label} returned no result")
            return False

        result = wrapped_result.result
        self.get_logger().info(
            f"gripper {label}: position={result.position:.3f}, "
            f"effort={result.effort:.3f}, stalled={result.stalled}, "
            f"reached_goal={result.reached_goal}"
        )

        # A real grasp may complete by stalling against the cup.
        if not result.reached_goal and not result.stalled:
            self.get_logger().error(f"gripper {label} did not complete")
            return False

        return True

    def _joint_topic(self, command: str) -> bool:
        cup = str(self.get_parameter("cup").value)
        topic = f"/grasp/cup_{cup}/{command}"
        try:
            completed = subprocess.run(
                ["gz", "topic", "-t", topic, "-m", "gz.msgs.Empty", "-p", ""],
                check=False,
                timeout=5.0,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().error(f"failed to publish {topic}: {exc}")
            return False
        if completed.returncode != 0:
            self.get_logger().error(f"publishing {topic} returned {completed.returncode}")
            return False
        self.get_logger().info(f"cup {command}ed")
        return True

    def _solve(self, label: str, xyz: np.ndarray, seed: np.ndarray) -> np.ndarray:
        q, position_error, angle_error = kin.ik_look_at(
            xyz,
            [0.0, 0.0, -1.0],
            kin.T_EE_TOOL,
            seed,
            table_z=0.0,
            clearance=0.05,
            n_restarts=30,
        )
        self.get_logger().info(
            f"{label} IK error: {position_error * 1000:.2f} mm, "
            f"{angle_error:.2f} deg"
        )
        if position_error > 0.005 or angle_error > 2.0:
            raise RuntimeError(f"no accurate IK solution for {label}")
        return q

    def run(self) -> bool:
        if not self._wait_until_ready():
            return False

        cup = str(self.get_parameter("cup").value).lower()
        known_targets = {
            "red": (0.33, -0.10, 0.23),
            "green": (0.45, 0.08, 0.23),
            "blue": (0.50, -0.12, 0.15),
        }
        x = float(self.get_parameter("x").value)
        y = float(self.get_parameter("y").value)
        lift_z = float(self.get_parameter("lift_z").value)
        if x == 0.0 and y == 0.0:
            if cup not in known_targets:
                self.get_logger().error(
                    f"unknown cup '{cup}'; supply non-zero x and y parameters"
                )
                return False
            x, y, default_lift_z = known_targets[cup]
            if lift_z == 0.0:
                lift_z = default_lift_z
        elif lift_z == 0.0:
            lift_z = 0.23
        grasp_z = float(self.get_parameter("grasp_z").value)
        move_time = float(self.get_parameter("move_time").value)
        hold_time = float(self.get_parameter("hold_time").value)

        self.get_logger().info(
            f"target cup={cup}, x={x:.3f}, y={y:.3f}, "
            f"grasp_z={grasp_z:.3f}, lift_z={lift_z:.3f}"
        )

        try:
            q_pre = self._solve("pre-grasp", np.array([x, y, lift_z]), self.q_now)
            q_grasp = self._solve("grasp", np.array([x, y, grasp_z]), q_pre)
        except RuntimeError as exc:
            self.get_logger().error(str(exc))
            return False

        use_sim_attach = bool(self.get_parameter("use_sim_attach").value)
        gripper_open = float(self.get_parameter("gripper_open").value)
        gripper_closed = float(self.get_parameter("gripper_closed").value)
        holding = False

        try:
            if use_sim_attach:
                if not self._joint_topic("detach"):
                    return False
            else:
                if not self._gripper("open", gripper_open):
                    return False

            if not self._move("pre-grasp", q_pre, move_time):
                return False
            if not self._move("grasp", q_grasp, move_time):
                return False

            if use_sim_attach:
                if not self._joint_topic("attach"):
                    return False
            else:
                if not self._gripper("close", gripper_closed):
                    return False
            holding = True

            if not self._move("lift", q_pre, move_time):
                return False
            self.get_logger().info(f"holding the cup for {hold_time:.1f} s")
            time.sleep(hold_time)
            if not self._move("place", q_grasp, move_time):
                return False

            if use_sim_attach:
                if not self._joint_topic("detach"):
                    return False
            else:
                if not self._gripper("open", gripper_open):
                    return False
            holding = False

            if not self._move("retreat", q_pre, move_time):
                return False
        finally:
            if holding:
                if use_sim_attach:
                    self._joint_topic("detach")
                else:
                    self._gripper("open", gripper_open)

        self.get_logger().info("grasp cycle completed successfully")
        return True


def main(args=None):
    rclpy.init(args=args)
    node = GraspExecutor()
    try:
        ok = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()

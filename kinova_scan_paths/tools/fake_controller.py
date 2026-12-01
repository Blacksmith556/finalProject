#!/usr/bin/env python3
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]


class FakeController(Node):
    def __init__(self):
        super().__init__("fake_joint_trajectory_controller")
        self.q = np.zeros(6)
        self.lock = threading.Lock()
        self.pub = self.create_publisher(JointState, "/joint_states", 10)
        self.create_timer(0.01, self.publish)
        ActionServer(self, FollowJointTrajectory, "/joint_trajectory_controller/follow_joint_trajectory",
                     self.execute)

    def publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = NAMES
        with self.lock:
            msg.position = [float(v) for v in self.q]
        self.pub.publish(msg)

    def execute(self, goal_handle):
        traj = goal_handle.request.trajectory
        order = [traj.joint_names.index(n) for n in NAMES]
        ts = [0.0] + [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points]
        with self.lock:
            qs = [self.q.copy()] + [np.array(p.positions)[order] for p in traj.points]
        t0 = time.time()
        while True:
            t = time.time() - t0
            if t >= ts[-1]:
                break
            k = max(i for i in range(len(ts)) if ts[i] <= t)
            s = (t - ts[k]) / max(ts[k + 1] - ts[k], 1e-9)
            with self.lock:
                self.q = (1 - s) * qs[k] + s * qs[k + 1]
            time.sleep(0.005)
        with self.lock:
            self.q = qs[-1]
        goal_handle.succeed()
        res = FollowJointTrajectory.Result()
        res.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return res


def main():
    rclpy.init()
    node = FakeController()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    ex.spin()


if __name__ == "__main__":
    main()

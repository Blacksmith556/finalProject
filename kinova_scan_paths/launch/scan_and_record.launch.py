import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TOPICS = ["/scan_camera/image", "/scan_camera/depth_image", "/scan_camera/camera_info",
          "/joint_states", "/tf", "/tf_static", "/clock"]


def _setup(context):
    path = LaunchConfiguration("path").perform(context)
    out = os.path.join(os.path.expanduser(LaunchConfiguration("out_dir").perform(context)),
                       os.path.basename(path).replace(".yaml", ""))
    os.makedirs(out, exist_ok=True)
    bag_dir = os.path.join(out, "bag")
    topics = TOPICS + (["/scan_camera/points"] if LaunchConfiguration("record_points").perform(context) == "true" else [])

    bag = ExecuteProcess(
        cmd=["ros2", "bag", "record", "-s", "mcap", "--use-sim-time", "-o", bag_dir] + topics,
        output="screen", sigterm_timeout="10")
    executor = Node(
        package="kinova_scan_paths", executable="scan_executor", output="screen",
        parameters=[{
            "path": path,
            "speed": float(LaunchConfiguration("speed").perform(context)),
            "use_sim_time": True,
            "log_dir": out,
            "tf_camera_frame": "scan_camera_optical_frame",
        }])
    return [
        bag,
        TimerAction(period=3.0, actions=[executor]),
        RegisterEventHandler(OnProcessExit(
            target_action=executor,
            on_exit=[TimerAction(period=2.0, actions=[EmitEvent(event=Shutdown(reason="scan finished"))])])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("path", default_value="P4_sweep"),
        DeclareLaunchArgument("speed", default_value="1.0"),
        DeclareLaunchArgument("out_dir", default_value="~/scan_data"),
        DeclareLaunchArgument("record_points", default_value="false",
                              description="also record the point cloud (large)"),
        OpaqueFunction(function=_setup),
    ])

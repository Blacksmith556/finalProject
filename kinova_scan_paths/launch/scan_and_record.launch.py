import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM = {
    "rgb": "/scan_camera/image",
    "depth": "/scan_camera/depth_image",
    "info": "/scan_camera/camera_info",
    "camera_frame": "scan_camera_optical_frame",
}
REAL = {
    "rgb": "/camera/color/image_raw",
    "depth": "/camera/aligned_depth_to_color/image_raw",
    "info": "/camera/color/camera_info",
    "camera_frame": "camera_color_optical_frame",
}


def _setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    real = arg("robot") == "real"
    cfg = dict(REAL if real else SIM)
    for k in cfg:
        if arg(k):
            cfg[k] = arg(k)

    path = arg("path")
    out = os.path.join(os.path.expanduser(arg("out_dir")), os.path.basename(path).replace(".yaml", ""))
    os.makedirs(out, exist_ok=True)
    topics = [cfg["rgb"], cfg["depth"], cfg["info"], "/joint_states", "/tf", "/tf_static"]
    if not real:
        topics.append("/clock")
        if arg("record_points") == "true":
            topics.append("/scan_camera/points")

    cmd = ["ros2", "bag", "record", "-s", "mcap", "-o", os.path.join(out, "bag")]
    if not real:
        cmd.append("--use-sim-time")
    bag = ExecuteProcess(cmd=cmd + topics, output="screen", sigterm_timeout="10")
    executor = Node(
        package="kinova_scan_paths", executable="scan_executor", output="screen",
        parameters=[{
            "path": path,
            "speed": float(arg("speed")),
            "use_sim_time": not real,
            "log_dir": out,
            "tf_camera_frame": cfg["camera_frame"],
            "mount_from_tf": real,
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
        DeclareLaunchArgument("robot", default_value="sim", description="sim | real"),
        DeclareLaunchArgument("path", default_value="P4_sweep"),
        DeclareLaunchArgument("speed", default_value="1.0"),
        DeclareLaunchArgument("out_dir", default_value="~/scan_data"),
        DeclareLaunchArgument("record_points", default_value="false",
                              description="also record the point cloud (sim only, large)"),
        DeclareLaunchArgument("rgb", default_value="", description="override the color topic"),
        DeclareLaunchArgument("depth", default_value="", description="override the depth topic"),
        DeclareLaunchArgument("info", default_value="", description="override the camera_info topic"),
        DeclareLaunchArgument("camera_frame", default_value="", description="override the camera optical frame"),
        OpaqueFunction(function=_setup),
    ])

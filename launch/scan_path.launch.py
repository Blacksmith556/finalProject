from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("path", default_value="P4_sweep",
                              description="P1_raster | P2_arc | P3_dome | P4_sweep | P5_pan, or a yaml file"),
        DeclareLaunchArgument("speed", default_value="1.0", description="time scaling, <1 is slower"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("log_dir", default_value="~/scan_logs"),
    ]
    node = Node(
        package="kinova_scan_paths",
        executable="scan_executor",
        output="screen",
        parameters=[{
            "path": LaunchConfiguration("path"),
            "speed": LaunchConfiguration("speed"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "log_dir": LaunchConfiguration("log_dir"),
        }],
    )
    return LaunchDescription(args + [node])

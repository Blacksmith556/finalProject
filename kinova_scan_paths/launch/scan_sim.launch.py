import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CAMERA_TOPICS = [
    "/scan_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
    "/scan_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
    "/scan_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
    "/scan_camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
]


def _setup(context):
    share = get_package_share_directory("kinova_scan_paths")
    kortex_share = get_package_share_directory("kortex_description")
    sim = os.path.join(share, "sim")
    headless = LaunchConfiguration("headless").perform(context).lower() in ("1", "true", "yes")

    with open(os.path.join(sim, "worlds", "scan_table.sdf.in")) as f:
        world = f.read().replace("@TEX@", os.path.join(sim, "textures"))
    world_file = os.path.join("/tmp", "kinova_scan_table.sdf")
    with open(world_file, "w") as f:
        f.write(world)

    import xacro
    mount = LaunchConfiguration("camera_mount").perform(context).split()
    if not mount:
        import yaml
        cam = yaml.safe_load(open(os.path.join(share, "config", "scan_setup.yaml")))["camera"]
        mount = [str(v) for v in list(cam["mount_xyz"]) + list(cam["mount_rpy"])]
    doc = xacro.process_file(
        os.path.join(sim, "urdf", "gen3_lite_scan.urdf.xacro"),
        mappings={
            "simulation_controllers": os.path.join(sim, "config", "controllers.yaml"),
            "initial_positions_file": os.path.join(sim, "config", "initial_positions.yaml"),
            "cam_x": mount[0], "cam_y": mount[1], "cam_z": mount[2],
            "cam_roll": mount[3], "cam_pitch": mount[4], "cam_yaw": mount[5],
        })
    robot_description = doc.toxml()
    try:
        plugins_xml = os.path.join(get_package_share_directory("gz_ros2_control"), "gz_hardware_plugins.xml")
        declared = open(plugins_xml).read()
        if "GzSimSystem" not in declared and "GazeboSimSystem" in declared:
            robot_description = robot_description.replace("gz_ros2_control/GzSimSystem",
                                                          "gz_ros2_control/GazeboSimSystem")
        elif "GzSimSystem" in declared:
            robot_description = robot_description.replace("gz_ros2_control/GazeboSimSystem",
                                                          "gz_ros2_control/GzSimSystem")
    except Exception:
        pass

    gz_cmd = ["gz", "sim", "-r", "-v", "2"]
    if headless:
        gz_cmd += ["-s", "--headless-rendering"]
    gz = ExecuteProcess(cmd=gz_cmd + [world_file], output="screen")

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
               parameters=[{"robot_description": robot_description, "use_sim_time": True}])
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-string", robot_description, "-name", "gen3_lite", "-allow_renaming", "true"])
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  arguments=CAMERA_TOPICS, parameters=[{"use_sim_time": True}])

    def spawner(name):
        return Node(package="controller_manager", executable="spawner", output="screen",
                    arguments=[name, "--controller-manager", "/controller_manager",
                               "--controller-manager-timeout", "120"],
                    parameters=[{"use_sim_time": True}])

    jsb = spawner("joint_state_broadcaster")
    jtc = spawner("joint_trajectory_controller")
    grip = spawner("gen3_lite_2f_gripper_controller")

    detach_sim_cups = ExecuteProcess(
        cmd=[
            "bash", "-c",
            "for n in $(seq 1 30); do "
            "  gz topic -l | grep -qx '/grasp/cup_red/detach' && break; "
            "  sleep 1; "
            "done; "
            "for cup in red green blue; do "
            "  echo \"Auto-detaching $cup...\"; "
            "  for n in 1 2 3 4 5; do "
            "    gz topic -t \"/grasp/cup_${cup}/detach\" "
            "      -m gz.msgs.Empty -p ''; "
            "    sleep 0.5; "
            "  done; "
            "done"
        ],
        output="screen",
    )

    return [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
                               os.pathsep.join([os.path.dirname(kortex_share),
                                                os.environ.get("GZ_SIM_RESOURCE_PATH", "")])),
        gz, rsp, bridge,
        TimerAction(period=3.0, actions=[spawn]),
        TimerAction(period=4.0, actions=[detach_sim_cups]),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[jtc, grip])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false",
                              description="true = no Gazebo window (server only, offscreen rendering)"),
        DeclareLaunchArgument("camera_mount", default_value="",
                              description="camera pose in end_effector_link: 'x y z roll pitch yaw' (m, rad). "
                                          "Empty = use camera.mount_xyz / mount_rpy from config/scan_setup.yaml"),
        OpaqueFunction(function=_setup),
    ])

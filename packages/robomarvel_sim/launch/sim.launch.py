"""Единый launch симуляции Robomarvel.

Собирается ступенями через аргументы, чтобы систему можно было
проверять по частям.

  ros2 launch robomarvel_sim sim.launch.py odom:=perfect
  ros2 launch robomarvel_sim sim.launch.py

Аргументы:
  world      путь к YAML мира (по умолчанию classroom.yaml из пакета)
  odom       icp | perfect   - настоящая ICP-одометрия или истинная поза (отладка)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = "robomarvel_sim"

RTABMAP_COMMON = {
    "Reg/Strategy": "1",
    "Reg/Force3DoF": "true",
    "Icp/Strategy": "1",
    "Icp/PointToPlane": "false",
    "Icp/PointToPlaneK": "0",
    "Icp/PointToPlaneRadius": "0",
    "Icp/VoxelSize": "0.05",
    "Icp/RangeMin": "0.05",
    "Icp/Iterations": "10",
    "Icp/Epsilon": "0.001",
    "Icp/MaxCorrespondenceDistance": "0.5",
    "Icp/OutlierRatio": "0.7",
    "Icp/CorrespondenceRatio": "0.05",
}


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory(PKG)

    world = LaunchConfiguration("world").perform(context)
    if not world:
        world = os.path.join(share, "config", "worlds", "classroom.yaml")
    world = os.path.abspath(os.path.expanduser(world))
    if not os.path.isfile(world):
        raise RuntimeError(f"Файл мира не найден: {world}")
    odom_mode = LaunchConfiguration("odom").perform(context)
    print(f"[sim.launch.py] мир: {world}")

    urdf_path = os.path.join(share, "urdf", "robot.urdf")
    with open(urdf_path, "r", encoding="utf-8") as fh:
        robot_description = fh.read()

    perfect_odom = odom_mode == "perfect"
    nodes = []

    nodes.append(Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    ))

    nodes.append(Node(
        package=PKG, executable="sim_hwnode", name="sim_hwnode", output="screen",
        parameters=[{"world": world, "publish_odom_tf": perfect_odom}],
    ))

    nodes.append(Node(
        package=PKG, executable="sim_lidar", name="sim_lidar", output="screen",
        parameters=[{"world": world}],
    ))

    nodes.append(Node(
        package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge",
        output="screen", parameters=[{"port": 8765, "address": "0.0.0.0"}],
    ))

    if not perfect_odom:
        nodes.append(TimerAction(period=2.0, actions=[Node(
            package="rtabmap_odom", executable="icp_odometry", name="icp_odometry",
            output="screen",
            parameters=[dict(RTABMAP_COMMON, **{
                "frame_id": "base_link",
                "odom_frame_id": "odom",
                "publish_tf": True,
                "wait_for_transform": 0.2,
                "approx_sync": True,
                "deskewing": False,
                "scan_range_max": 12.0,
                "Odom/Strategy": "0",
                "Odom/GuessMotion": "true",
                "Odom/ResetCountdown": "0",
                "Odom/ScanKeyFrameThr": "0.6",
                "Icp/MaxTranslation": "2.0",
                "OdomF2M/ScanSubtractRadius": "0.05",
                "OdomF2M/ScanMaxSize": "15000",
                "OdomF2M/BundleAdjustment": "false",
            })],
            remappings=[
                ("scan", "/scan"),
                ("scan_cloud", "/unused_scan_cloud"),
                ("odom", "/icp/odom"),
            ],
        )]))

    nodes.append(Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="static_map_odom",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", "map", "--child-frame-id", "odom",
        ],
    ))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=""),
        DeclareLaunchArgument("odom", default_value="icp",
                              choices=["icp", "perfect"]),
        OpaqueFunction(function=launch_setup),
    ])

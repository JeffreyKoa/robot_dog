"""单独或随建图拉起地图后处理编排节点。"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    map_dir = DeclareLaunchArgument("map_dir", default_value="/home/robot/maps/odin1")
    map_bin = DeclareLaunchArgument("map_bin", default_value="")
    nav_map_dir = DeclareLaunchArgument("nav_map_dir", default_value="/home/robot/maps")
    z_min = DeclareLaunchArgument("z_min", default_value="-0.20")
    write_manifest_path = DeclareLaunchArgument("write_manifest_path", default_value="")

    nn = os.environ.get("ROBOT_NS", "")

    node = Node(
        package="d1_nav_bringup",
        executable="map_postprocess",
        name="map_postprocess",
        output="screen",
        namespace=nn,
        parameters=[
            {
                "default_map_dir": LaunchConfiguration("map_dir"),
                "default_map_bin": LaunchConfiguration("map_bin"),
                "default_nav_map_dir": LaunchConfiguration("nav_map_dir"),
                "default_z_min": LaunchConfiguration("z_min"),
                "write_manifest_path": LaunchConfiguration("write_manifest_path"),
            }
        ],
    )

    return LaunchDescription(
        [
            map_dir,
            map_bin,
            nav_map_dir,
            z_min,
            write_manifest_path,
            node,
        ]
    )
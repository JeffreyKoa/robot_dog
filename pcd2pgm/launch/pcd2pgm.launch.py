import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("pcd2pgm"), "config", "pcd.yaml")
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")
    file_path = LaunchConfiguration(
        "file_path", default="/home/robot/maps/cloud/map_0731.ply"
    )

    thre_z_min = LaunchConfiguration("z_min", default="-0.20")
    leaf_size = LaunchConfiguration("leaf_size", default="0.0")
    flag_map_file = LaunchConfiguration("flag_map_file", default="true")
    map_file_name = LaunchConfiguration(
        "map_file_name", default="map_01"
    )

    pcd2pgm_node = Node(
        package="pcd2pgm",
        executable="pcd2pgm_node",
        output="screen",
        parameters=[
            config,
            {
                "use_sim_time": use_sim_time,
                "file_path": file_path,
                "thre_z_min": thre_z_min,
                "leaf_size": leaf_size,
                "flag_map_file": flag_map_file,
                "map_file_name": map_file_name,
            },
        ],
    )

    return LaunchDescription([pcd2pgm_node])

"""建图入口：Odin 模式 1，不启动 Nav2（遥控采集用）。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    map_dir = DeclareLaunchArgument(
        "map_dir",
        default_value="/home/robot/maps/odin1",
        description="Odin 建图输出目录",
    )
    map_bin = DeclareLaunchArgument(
        "map_bin",
        default_value="",
        description="建图输出 .bin 文件名（必填）",
    )
    nav_map_dir = DeclareLaunchArgument(
        "nav_map_dir",
        default_value="/home/robot/maps",
        description="Nav2 栅格图输出目录",
    )
    z_min = DeclareLaunchArgument("z_min", default_value="-0.20")
    # 真机 SSH 通常无 DISPLAY，默认不启 RViz（本机有桌面可 show_rviz:=true）
    show_rviz = DeclareLaunchArgument("show_rviz", default_value="false")
    start_map_postprocess = DeclareLaunchArgument(
        "start_map_postprocess",
        default_value="true",
        description="是否拉起地图后处理节点（save 后可 service 自动转图）",
    )
    write_manifest_path = DeclareLaunchArgument(
        "write_manifest_path",
        default_value="",
        description="后处理成功后可选写入的 manifest 路径",
    )

    share = get_package_share_directory("d1_nav_bringup")
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "d1_slam.py")),
        launch_arguments={
            "map_dir": LaunchConfiguration("map_dir"),
            "map_bin": LaunchConfiguration("map_bin"),
            "show_rviz": LaunchConfiguration("show_rviz"),
        }.items(),
    )

    postprocess = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share, "launch", "map_postprocess.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("start_map_postprocess")),
        launch_arguments={
            "map_dir": LaunchConfiguration("map_dir"),
            "map_bin": LaunchConfiguration("map_bin"),
            "nav_map_dir": LaunchConfiguration("nav_map_dir"),
            "z_min": LaunchConfiguration("z_min"),
            "write_manifest_path": LaunchConfiguration("write_manifest_path"),
        }.items(),
    )

    hint = LogInfo(
        msg=(
            "[d1_mapping] Odin 建图；结束后执行 "
            "share/d1_nav_bringup/scripts/save_map_and_postprocess.sh "
            "（或手动 ros2 service call map_postprocess/run）。"
        )
    )

    return LaunchDescription(
        [
            hint,
            map_dir,
            map_bin,
            nav_map_dir,
            z_min,
            show_rviz,
            start_map_postprocess,
            write_manifest_path,
            slam,
            postprocess,
        ]
    )
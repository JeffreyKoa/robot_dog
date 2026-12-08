"""导航 + 巡检：重定位/Nav2 后由 patrol_navigate 发送多点目标。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _validate_assembly_mode(context, *args, **kwargs):
    assembly_mode = (
        LaunchConfiguration("assembly_mode").perform(context).strip().lower()
    )
    if assembly_mode not in ("split", "combined"):
        raise RuntimeError(
            "assembly_mode is required; select split or combined to match the "
            f"physical D1 body, got: {assembly_mode!r}"
        )
    return []


def generate_launch_description():
    pkg_share = get_package_share_directory("d1_nav_bringup")
    default_wp = os.path.join(pkg_share, "config", "patrol_waypoints.example.yaml")

    manifest = DeclareLaunchArgument("manifest", default_value="")
    map_dir = DeclareLaunchArgument("map_dir", default_value="/home/robot/maps/odin1")
    map_bin = DeclareLaunchArgument("map_bin", default_value="")
    map_yaml = DeclareLaunchArgument("map_yaml", default_value="")
    nav_map_dir = DeclareLaunchArgument("nav_map_dir", default_value="")
    waypoints_file = DeclareLaunchArgument("waypoints_file", default_value=default_wp)
    patrol_start_delay = DeclareLaunchArgument(
        "patrol_start_delay",
        default_value="30.0",
        description="导航栈就绪后再启动巡检节点（秒）",
    )
    safety_replan_block_sec = DeclareLaunchArgument(
        "safety_replan_block_sec",
        default_value="2.0",
        description="SDK 安全层连续完全拦截正向命令多久后触发重新规划（秒）",
    )
    safety_replan_cooldown_sec = DeclareLaunchArgument(
        "safety_replan_cooldown_sec",
        default_value="4.0",
        description="安全闭锁重规划后等待多久再允许下一次（秒）",
    )
    safety_replan_max_attempts = DeclareLaunchArgument(
        "safety_replan_max_attempts",
        default_value="3",
        description="单个目标因安全闭锁可重新规划的最大次数",
    )
    show_rviz = DeclareLaunchArgument(
        "show_rviz",
        default_value="false",
        description="巡检默认不起 rviz2（板卡负载高，2026-11-25 减负）",
    )
    use_scan = DeclareLaunchArgument(
        "use_scan",
        default_value="false",
        description="点云转激光 scan 参数集",
    )
    assembly_mode = DeclareLaunchArgument(
        "assembly_mode",
        default_value="",
        description="必填。D1物理拼接尺寸: split(单机) / combined(两机合体)，仅站立profile",
    )
    use_scan360 = DeclareLaunchArgument(
        "use_scan360",
        default_value="false",
        description="启用 sliding_map /scan_360 参数集(scan360)",
    )
    pc_filter_flag = DeclareLaunchArgument(
        "pc_filter_flag",
        default_value="true",
        description="是否启用 pointcloud_filter",
    )
    nav_param_suff = DeclareLaunchArgument(
        "nav_param_suff",
        default_value="",
        description="Nav2 参数后缀: 空 / scan / obs / shim",
    )
    nav2_start_delay = DeclareLaunchArgument(
        "nav2_start_delay",
        default_value="60.0",
        description="重定位先启动后，延迟再启 Nav2（秒）",
    )

    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "d1_nav.launch.py")),
        launch_arguments={
            "manifest": LaunchConfiguration("manifest"),
            "map_dir": LaunchConfiguration("map_dir"),
            "map_bin": LaunchConfiguration("map_bin"),
            "map_yaml": LaunchConfiguration("map_yaml"),
            "nav_map_dir": LaunchConfiguration("nav_map_dir"),
            "assembly_mode": LaunchConfiguration("assembly_mode"),
            "show_rviz": LaunchConfiguration("show_rviz"),
            "use_scan": LaunchConfiguration("use_scan"),
            "use_scan360": LaunchConfiguration("use_scan360"),
            "pc_filter_flag": LaunchConfiguration("pc_filter_flag"),
            "nav_param_suff": LaunchConfiguration("nav_param_suff"),
            "nav2_start_delay": LaunchConfiguration("nav2_start_delay"),
        }.items(),
    )

    patrol_node = Node(
        package="d1_nav_bringup",
        executable="patrol_navigate",
        name="patrol_navigate",
        output="screen",
        parameters=[{
            "waypoints_file": LaunchConfiguration("waypoints_file"),
            "safety_replan_block_sec": ParameterValue(
                LaunchConfiguration("safety_replan_block_sec"), value_type=float),
            "safety_replan_cooldown_sec": ParameterValue(
                LaunchConfiguration("safety_replan_cooldown_sec"), value_type=float),
            "safety_replan_max_attempts": ParameterValue(
                LaunchConfiguration("safety_replan_max_attempts"), value_type=int),
        }],
    )

    delayed_patrol = TimerAction(
        period=LaunchConfiguration("patrol_start_delay"),
        actions=[patrol_node],
    )

    return LaunchDescription(
        [
            manifest,
            map_dir,
            map_bin,
            map_yaml,
            nav_map_dir,
            waypoints_file,
            patrol_start_delay,
            safety_replan_block_sec,
            safety_replan_cooldown_sec,
            safety_replan_max_attempts,
            show_rviz,
            use_scan,
            assembly_mode,
            use_scan360,
            pc_filter_flag,
            nav_param_suff,
            nav2_start_delay,
            OpaqueFunction(function=_validate_assembly_mode),
            nav,
            delayed_patrol,
        ]
    )

"""
重定位 + Nav2 总入口：统一 map_dir / map_bin / map_yaml，可选 manifest 与 Nav2 延迟启动。
"""

import os
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _load_manifest(manifest_path: str) -> dict:
    with open(manifest_path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    return data


def _resolve_map_bundle(context):
    manifest_path = LaunchConfiguration("manifest").perform(context).strip()
    map_dir = LaunchConfiguration("map_dir").perform(context).strip()
    map_bin = LaunchConfiguration("map_bin").perform(context).strip()
    map_yaml = LaunchConfiguration("map_yaml").perform(context).strip()
    nav_map_dir = LaunchConfiguration("nav_map_dir").perform(context).strip()
    legacy_map = LaunchConfiguration("map").perform(context).strip()

    if manifest_path:
        if not os.path.isfile(manifest_path):
            raise RuntimeError(f"manifest 不存在: {manifest_path}")
        m = _load_manifest(manifest_path)
        map_dir = m.get("map_dir", map_dir)
        map_bin = m.get("map_bin", map_bin)
        map_yaml = m.get("map_yaml", map_yaml)
        nav_map_dir = m.get("nav_map_dir", nav_map_dir) or map_dir

    if legacy_map and legacy_map != "/home/robot/maps/map_real_0803_fix.yaml":
        if os.path.isfile(legacy_map):
            nav_map_dir = os.path.dirname(legacy_map)
            map_yaml = os.path.basename(legacy_map)
        elif not map_yaml:
            raise RuntimeError(
                f"参数 map 不是有效文件: {legacy_map}；请改用 map_yaml + nav_map_dir 或 manifest"
            )

    if not nav_map_dir:
        nav_map_dir = map_dir

    if not map_bin:
        raise RuntimeError(
            "map_bin 必填（Odin 重定位 .bin）。示例: map_bin:=site01.bin "
            "或 manifest:=.../site_manifest.yaml"
        )
    if not map_yaml:
        raise RuntimeError(
            "map_yaml 必填（Nav2 栅格地图）。示例: map_yaml:=site01.yaml"
        )

    return {
        "map_dir": map_dir,
        "map_bin": map_bin,
        "map_yaml": map_yaml,
        "nav_map_dir": nav_map_dir,
    }


def launch_setup(context, *args, **kwargs):
    assembly_mode = (
        LaunchConfiguration("assembly_mode").perform(context).strip().lower()
    )
    if assembly_mode not in ("split", "combined"):
        raise RuntimeError(
            "assembly_mode is required; select split or combined to match the "
            f"physical D1 body, got: {assembly_mode!r}"
        )

    d1_publish = LaunchConfiguration("d1_publish")
    use_scan_raw = LaunchConfiguration("use_scan").perform(context).strip().lower()
    use_scan360_raw = LaunchConfiguration("use_scan360").perform(context).strip().lower()
    pc_filter_flag = LaunchConfiguration("pc_filter_flag")
    nav_param_suff = LaunchConfiguration("nav_param_suff").perform(context).strip()
    nav2_start_delay = LaunchConfiguration("nav2_start_delay")
    nav2_autostart = LaunchConfiguration("nav2_autostart")
    # P2-5 防呆：单独传 nav_param_suff:=scan/scan360 时自动联动 use_scan:=true，避免无 /scan 发布者。
    # scan360 以 /scan(PC_to_SCAN) 为 sliding_map 输入，故 use_scan360 联动 use_scan。
    effective_use_scan = "true" if (
        use_scan_raw == "true" or use_scan360_raw == "true" or nav_param_suff in ("scan", "scan360")
    ) else "false"
    effective_scan360 = "true" if (
        use_scan360_raw == "true" or nav_param_suff == "scan360"
    ) else "false"
    effective_suff = (
        "scan360" if effective_scan360 == "true"
        else ("scan" if effective_use_scan == "true" else nav_param_suff)
    )

    bundle = _resolve_map_bundle(context)
    map_dir = bundle["map_dir"]
    map_bin = bundle["map_bin"]
    map_yaml = bundle["map_yaml"]
    nav_map_dir = bundle["nav_map_dir"]

    d1_nav_bringup_share = get_package_share_directory("d1_nav_bringup")
    launch_dir = os.path.join(d1_nav_bringup_share, "launch")

    reloc_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "d1_reloc.py")),
        launch_arguments={
            "d1_publish": d1_publish,
            "assembly_mode": assembly_mode,
            "map_dir": map_dir,
            "map_bin": map_bin,
            "use_scan": effective_use_scan,
        }.items(),
    )

    nav2_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "d1_nav2.py")),
        launch_arguments={
            "assembly_mode": assembly_mode,
            "map_dir": map_dir,
            "map_yaml": map_yaml,
            "nav_map_dir": nav_map_dir,
            "use_scan": effective_use_scan,
            "use_scan360": effective_scan360,
            "pc_filter_flag": pc_filter_flag,
            "nav_param_suff": effective_suff,
            "nav2_start_delay": nav2_start_delay,
            "autostart": nav2_autostart,
            "show_rviz": LaunchConfiguration("show_rviz"),
        }.items(),
    )

    summary = LogInfo(
        msg=(
            f"[d1_nav] map_dir={map_dir} map_bin={map_bin} "
            f"nav_map_dir={nav_map_dir} map_yaml={map_yaml} "
            f"nav2_start_delay={nav2_start_delay.perform(context)}s"
        )
    )

    return [summary, reloc_node, nav2_node]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", description="是否使用仿真时间"
        ),
        DeclareLaunchArgument(
            "manifest",
            default_value="",
            description="地图资产 manifest YAML（map_dir/map_bin/map_yaml）",
        ),
        DeclareLaunchArgument(
            "map_dir",
            default_value="/home/robot/maps/odin1",
            description="Odin .bin 目录",
        ),
        DeclareLaunchArgument(
            "map_bin",
            default_value="",
            description="Odin 重定位地图文件名，须 .bin 结尾",
        ),
        DeclareLaunchArgument(
            "map_yaml",
            default_value="",
            description="Nav2 栅格地图 yaml 文件名（相对 nav_map_dir）",
        ),
        DeclareLaunchArgument(
            "nav_map_dir",
            default_value="",
            description="Nav2 地图目录，默认与 map_dir 相同",
        ),
        DeclareLaunchArgument(
            "map",
            default_value="/home/robot/maps/map_real_0803_fix.yaml",
            description="（兼容）Nav2 地图完整路径；非默认时请为有效文件",
        ),
        DeclareLaunchArgument(
            "d1_publish",
            default_value="False",
            description="是否发布 D1 robot_description / joint_state（真机 False）",
        ),
        DeclareLaunchArgument(
            "assembly_mode",
            default_value="",
            description="必填。D1物理拼接尺寸: split(单机) / combined(两机合体)，仅站立profile",
        ),
        DeclareLaunchArgument(
            "use_scan",
            default_value="false",
            description="点云转激光 scan 参数集",
        ),
        DeclareLaunchArgument(
            "use_scan360",
            default_value="false",
            description="启用 sliding_map /scan_360 参数集(scan360)",
        ),
        DeclareLaunchArgument(
            "pc_filter_flag",
            default_value="true",
            description="是否启用 pointcloud_filter",
        ),
        DeclareLaunchArgument(
            "show_rviz",
            default_value="true",
            description="是否启动 rviz2；现场板卡负载高，巡检默认 false（2026-11-25 减负）",
        ),
        DeclareLaunchArgument(
            "nav_param_suff",
            default_value="",
            description="Nav2 参数后缀: 空 / scan / obs / shim",
        ),
        DeclareLaunchArgument(
            "nav2_start_delay",
            default_value="60.0",
            description="重定位先启动后，延迟再启 Nav2（秒）；60s 让 Odin 先完成重定位(2026-11-25 连续测试时 Nav2 抢占 CPU 饿死 Odin)",
        ),
        DeclareLaunchArgument(
            "nav2_autostart",
            default_value="true",
            description="Nav2 lifecycle autostart；wait_reloc 时可设 false 手动激活",
        ),
    ]

    ld = LaunchDescription(declared_arguments)
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld

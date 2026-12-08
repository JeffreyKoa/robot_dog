"""
D1机器狗 + Odin1 建图
基于ROS 2 Humble / Nav2
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    OpaqueFunction,
    DeclareLaunchArgument,
)
from launch.conditions import IfCondition
from launch.substitutions import ( 
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node


def get_odin_runtime_dir():
    # Resolve the writable runtime directory that stores calib.yaml.
    # Priority: ODIN_CALIB_DIR -> ROS_HOME -> ~/.ros -> /tmp.
    # Must stay in sync with get_odin_runtime_dir() in host_sdk_sample.cpp.
    custom = os.environ.get("ODIN_CALIB_DIR")
    if custom:
        return custom
    ros_home = os.environ.get("ROS_HOME")
    if ros_home:
        return os.path.join(ros_home, "odin_ros_driver")
    home = os.environ.get("HOME")
    if home:
        return os.path.join(home, ".ros", "odin_ros_driver")
    return "/tmp/odin_ros_driver"


def get_src_or_share_dir(package_name):
    path = get_package_share_directory(package_name)
    install_pos = path.find("/install")
    if install_pos != -1:
        workspace_root = path[:install_pos]
        file_path = os.path.join(
            workspace_root,
            "src",
            package_name,
        )
        return file_path
    return path


def update_odin1_config(file_path: str, params: dict) -> None:
    """
    替换配置文件中指定键的值，保留其他内容不变。

    参数:
        file_path (str): 配置文件的路径
        params (dict): 键值对字典, key 为配置项名称(如 'custom_map_mode'),value 为新值

    说明:
        - 忽略空行和注释行（行首或前导空格后以 '#' 开头）
        - 每行格式: [空格] key : value [ # comment ], key 前后空格会被去除，只匹配键名
        - 替换时只更新冒号后的 value 部分，保留冒号后的空格、注释前的空格和注释内容
        - 若新值为字符串，会自动添加双引号（若尚未包含引号）
        - 无匹配 key 的行保持原样
    """
    try:
        with open(file_path, "r", encoding="utf-8") as f:
            lines = f.readlines()
    except FileNotFoundError:
        raise FileNotFoundError(f"配置文件不存在: {file_path}")

    new_lines = []
    for line in lines:
        # 保留换行符
        if line.endswith("\n"):
            if line.endswith("\r\n"):
                eol = "\r\n"
                content = line[:-2]
            else:
                eol = "\n"
                content = line[:-1]
        else:
            eol = ""
            content = line

        # 跳过注释行（忽略前导空格）
        if content.lstrip().startswith("#"):
            new_lines.append(line)
            continue

        colon_idx = content.find(":")
        if colon_idx == -1:
            new_lines.append(line)
            continue

        key = content[:colon_idx].strip()
        if key not in params:
            new_lines.append(line)
            continue

        # 确定 value 起始位置（冒号后第一个非空格字符）
        pos = colon_idx + 1
        while pos < len(content) and content[pos].isspace():
            pos += 1

        # 若冒号后无内容，直接插入新值（保留一个空格）
        if pos >= len(content):
            new_content = content[: colon_idx + 1] + " " + str(params[key])
            new_lines.append(new_content + eol)
            continue

        # 查找注释位置（从 pos 开始）
        comment_idx = content.find("#", pos)
        value_end = comment_idx if comment_idx != -1 else len(content)

        # 提取原 value 部分（包括尾部空格）
        orig_value_with_tail = content[pos:value_end]
        orig_value = orig_value_with_tail.rstrip()  # 去掉尾部空格
        tail_spaces = orig_value_with_tail[len(orig_value) :]  # 原尾部空格字符串

        # 处理新值：字符串自动加双引号
        new_val = params[key]
        if isinstance(new_val, str):
            # 若尚未包含引号，则添加双引号
            if not (new_val.startswith('"') and new_val.endswith('"')) and not (
                new_val.startswith("'") and new_val.endswith("'")
            ):
                new_val = '"' + new_val + '"'
        new_val_str = str(new_val)  # 数字、列表、布尔等直接转字符串

        # 构造新行：前缀 + 新值 + 原尾部空格 + 注释（若有）
        new_content = content[:pos] + new_val_str + tail_spaces + content[value_end:]
        new_lines.append(new_content + eol)

    # 写回文件
    with open(file_path, "w", encoding="utf-8") as f:
        f.writelines(new_lines)


def launch_setup(context, *args, **kwargs):
    nn = os.environ.get("ROBOT_NS", "")  # source /opt/d1_ros2/namespace.sh 才有值
    # 注意：tf2_ros 监听器固定订阅绝对 /tf、/tf_static，不能把 TF 重映射进命名空间
    # （否则 Nav2 读不到 map/odom 帧，2026-11-20 现场踩坑）。多机用 ROS_DOMAIN_ID 隔离。
    tf_remaps = []

    show_rviz = LaunchConfiguration("show_rviz")
    map_dir = LaunchConfiguration("map_dir").perform(context)
    map_bin = LaunchConfiguration("map_bin").perform(context).strip()
    if not map_bin:
        raise RuntimeError(
            "建图必须指定 map_bin（.bin 文件名），例如: map_bin:=site01.bin"
        )
    if not map_bin.endswith(".bin"):
        raise RuntimeError(f"map_bin 须以 .bin 结尾，当前: {map_bin}")

    d1_nav_bringup_share = get_package_share_directory("d1_nav_bringup")
    # 启动Odin1， TODO: 注意修改custom_map_mode
    odin1_dir = get_src_or_share_dir("odin_ros_driver")
    odin1_config_path = os.path.join(odin1_dir, "config", "control_command.yaml")

    # 更新Odin1配置文件, 1建图
    params = {
        "custom_map_mode": 1,
        # 官方调用流程要求建图前将 save_map 初始化为 0(保存完成设备自动回 0)，
        # 显式写入避免 yaml 残留上次的 1 导致开流即触发保存(2026-11-30 补)。
        "save_map": 0,
        "use_host_ros_time": 2,
        "sendrgb": 1,
        "sendrgbcompressed": 1,
        "mapping_result_dest_dir": map_dir,
        "mapping_result_file_name": map_bin,
    }
    update_odin1_config(odin1_config_path, params)

    # config_file 配置无用， host_sdk_sample不读config_file参数
    host_sdk_node = Node(
        package="odin_ros_driver",
        executable="host_sdk_sample",
        name="host_sdk_sample",
        output="screen",
        namespace=nn,
        parameters=[{"config_file": odin1_config_path}],
        remappings=tf_remaps,
    )

    rviz_config_dir = os.path.join(d1_nav_bringup_share, "rviz", "d1_slam.rviz")

    rviz_node = Node(
        condition=IfCondition(show_rviz),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_dir],
        output="screen",
        namespace=nn,
    )

    nodes = [host_sdk_node, rviz_node] 

    return nodes


def generate_launch_description():
    """
    生成Launch描述
    1. 启动Odin1模组, 通过Odin1官方驱动
    """

    # ==========================================
    # 1. 声明启动参数
    # ==========================================
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", description="是否使用仿真时间"
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "show_rviz",
            default_value="False",
            description="是否显示rviz2",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "map_dir",
            default_value="/home/robot/maps/odin1",
            description="odin1默认保存map的目录",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "map_bin",
            default_value="",
            description="odin1保存的map文件名,.bin结尾",
        )
    )

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )

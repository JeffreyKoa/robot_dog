"""
D1机器狗 + Odin1 重定位
基于ROS 2 Humble / Nav2
"""

import os
import yaml
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    OpaqueFunction,
    DeclareLaunchArgument,
    GroupAction,
    TimerAction,
)

from launch.conditions import IfCondition, evaluate_condition_expression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from launch_ros.descriptions import ComposableNode, ParameterFile

from nav2_common.launch import RewrittenYaml


def read_urdf(d1_description_share, filename="robot.xacro"):
    robot_xacro_path = os.path.join(
        d1_description_share,
        "xacro",
        filename,
    )

    robot_description = xacro.process_file(
        robot_xacro_path, mappings={"hw_env": "hw"}
    ).toxml()

    return robot_description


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
    # remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    flag_d1_publish = LaunchConfiguration("d1_publish")

    file = LaunchConfiguration("urdf_file").perform(context)

    d1_nav_bringup_share = get_package_share_directory("d1_nav_bringup")


    odin1_description = read_urdf(d1_nav_bringup_share, file)

    print(odin1_description)


    # D1包括Odin1连接发布 TODO 考虑到多机通信，odin1的tf和topic可能需要namespace, 可能需要remapping
    odin1_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="odin1_state_publisher",
        output="screen",
        namespace=nn,
        parameters=[
            {"robot_description": odin1_description},
            {"frame_prefix": nn + "/"},
        ],
        # remappings=remappings,
    )

    # 关节发布，如启动d1_bringup, 则不需要joint_state_publisher
    joint_state_publisher_gui = Node(
        condition=IfCondition(flag_d1_publish),
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
        namespace=nn,
        # parameters=[{"robot_description_topic": nn + "/robot_description"}],
        # remappings=remappings,
    )

    # if nn != "":
    #     static_base_to_base_node = Node(
    #         package="tf2_ros",
    #         executable="static_transform_publisher",
    #         name="static_base_to_base_link",
    #         output="screen",
    #         namespace=nn,
    #         arguments=[
    #             "0",
    #             "0",
    #             "0",
    #             "0",
    #             "0",
    #             "0",
    #             "base_link",
    #             nn + "/base_link",
    #         ],
    #     )

    wait_robot_desc_ready = TimerAction(period=1.0, actions=[joint_state_publisher_gui])


    # robot_state_pub_node1要在odin1_state_pub_node后面启动，
    # 不然2个同时发布/robot_description topic,
    # 导致joint_state_publisher_gui读到没有关节的robot_description, 无法正常显示
    nodes = [
        odin1_state_pub_node,
    ]

    # if nn != "":
    #     nodes.append(static_base_to_base_node)

    nodes.extend(
        [
            wait_robot_desc_ready,
        ]
    )

    return nodes


def generate_launch_description():
    """
    生成Launch描述
    1. 启动Odin1模组, 通过Odin1官方驱动
    2. 发布robot_description URDF
    3. 启动Nav2导航栈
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
            "urdf_file",
            default_value="test.xacro",
            description="xacro文件名",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "d1_publish",
            default_value="False",
            description="是否发布D1的robot_description和joint_state",
        )
    )

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )

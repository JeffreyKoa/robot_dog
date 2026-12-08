"""
D1机器狗 + Odin1 重定位
基于ROS 2 Humble / Nav2
"""

import math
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


def read_urdf(d1_description_share, filename="robot.xacro", assembly_mode="combined"):
    robot_xacro_path = os.path.join(
        d1_description_share,
        "xacro",
        filename,
    )

    mappings = {"hw_env": "hw"}
    if filename == "odin1_link.xacro":
        if assembly_mode not in ("split", "combined"):
            raise RuntimeError(
                f"assembly_mode must be split or combined, got: {assembly_mode}"
            )
        # xacro base_x is the base_link offset relative to the Odin sensor frame.
        mappings["base_x"] = "-0.151" if assembly_mode == "split" else "-0.3385"
    robot_description = xacro.process_file(robot_xacro_path, mappings=mappings).toxml()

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
    # 注意：tf2_ros 监听器（Nav2 costmap、tf2_echo 等）固定订阅绝对 /tf、/tf_static，
    # 若把 TF 重映射进 ROBOT_NS，Nav2 将读不到 map/odom 等帧（2026-11-20 现场踩坑）。
    # 多机场景用 ROS_DOMAIN_ID 隔离，不做 TF 命名空间化。
    tf_remaps = []

    flag_d1_publish = LaunchConfiguration("d1_publish")
    use_scan = LaunchConfiguration("use_scan", default="false")
    assembly_mode = (
        LaunchConfiguration("assembly_mode", default="")
        .perform(context)
        .strip()
        .lower()
    )
    if assembly_mode not in ("split", "combined"):
        raise RuntimeError(f"assembly_mode must be split or combined, got: {assembly_mode}")
    map_dir = LaunchConfiguration("map_dir").perform(context)
    map_bin = LaunchConfiguration("map_bin").perform(context)

    # d1实体上实际urdf是ddt_bringup里的two_robot.xacro，这里使用d1_description里的robot.xacro，兼容测试环境没有ddt_bringup包
    d1_description_share = get_package_share_directory("d1_description")
    d1_nav_bringup_share = get_package_share_directory("d1_nav_bringup")

    d1_description = read_urdf(d1_description_share, "robot.xacro")
    odin1_description = read_urdf(
        d1_nav_bringup_share, "odin1_link.xacro", assembly_mode=assembly_mode
    )


    # D1 机器狗发布，如启动d1_bringup, 则不需要robot_state_pub_node1
    robot_state_pub_node1 = Node(
        condition=IfCondition(flag_d1_publish),
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher1",
        output="screen",
        namespace=nn,
        parameters=[
            {"robot_description": d1_description},
            {"frame_prefix": nn + "/"},
        ],
        remappings=tf_remaps,
    )
    odin1_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="odin1_state_publisher",
        output="screen",
        namespace=nn,
        parameters=[
            {"robot_description": odin1_description},
            # {"frame_prefix": nn + "/"},
        ],
        # 2026-11-30 减负(A1):odin1 URDF 全部为 fixed 关节,但 robot_state_publisher
        # 默认订阅 joint_states,会在底盘 200Hz+ 腿关节流上反复重算静态树,
        # 实测白烧 ~25% 单核(load 22 现场 top 采样)。重映射到空话题即不再重算,
        # tf_static(base_link->odin1_base_link->imu)输出不变,零功能影响。
        remappings=tf_remaps + [("joint_states", "joint_states_unused")],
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

    if nn != "":
        static_base_to_base_node = Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="static_base_to_base_link",
            output="screen",
            namespace=nn,
            arguments=[
                "0",
                "0",
                "0",
                "0",
                "0",
                "0",
                "base_link",
                nn + "/base_link",
            ],
        )

    wait_robot_desc_ready = TimerAction(period=1.0, actions=[joint_state_publisher_gui])

    # 启动Odin1， TODO: 注意修改custom_map_mode，custom_init_pos，relocalization_map_abs_path
    odin1_dir = get_src_or_share_dir("odin_ros_driver")
    odin1_config_path = os.path.join(odin1_dir, "config", "control_command.yaml")
    calib_file_path = os.path.join(get_odin_runtime_dir(), "calib.yaml")

    # Odin FAQ：custom_init_pos 可加速/稳定重定位，但必须回到该位姿附近启动。
    # 出发点由 patrol_navigate 在定位稳定后写入 home_{stem}.yaml；
    # 用 bin 大小+mtime 校验，新地图(重新建图)自动失效并回退地图原点。
    # custom_init_pos 格式已核实为 7 元素 [x, y, z, qx, qy, qz, qw]
    # (2026-11-30 狗上只读核实:真机 control_command.yaml 即 7 元素且带有效四元数)。
    def _yaw_to_quat(yaw):
        return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))

    # 地图原点复位值(无出发点/出发点失效时显式写回,防止上一次巡检的旧锚点残留)
    _INIT_POS_ORIGIN = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]

    init_pose = None
    try:
        import yaml as _yaml
        map_stem = os.path.splitext(os.path.basename(map_bin))[0]
        home_file = os.path.join("/home/robot/maps", f"home_{map_stem}.yaml")
        if os.path.isfile(home_file):
            home = _yaml.safe_load(open(home_file, encoding="utf-8")) or {}
            bin_path = os.path.join(map_dir, map_bin)
            st = os.stat(bin_path)
            size_ok = st.st_size == int(home.get("bin_size", -1))
            mtime_ok = abs(st.st_mtime - float(home.get("bin_mtime", 0.0))) <= 2.0
            if size_ok and mtime_ok:
                qx, qy, qz, qw = _yaw_to_quat(float(home["yaw"]))
                init_pose = [float(home["x"]), float(home["y"]), 0.0, qx, qy, qz, qw]
                print(
                    f"[d1_reloc] 使用记录出发点 init_pos: "
                    f"x={home['x']} y={home['y']} yaw={home['yaw']}", flush=True,
                )
            else:
                print(
                    "[d1_reloc] 出发点与当前地图不匹配(重新建图?),回退地图原点", flush=True,
                )
        else:
            print(
                "[d1_reloc] 未记录出发点,首次启动请回到建图起点附近(默认 init_pos=原点)",
                flush=True,
            )
    except Exception as exc:  # noqa: BLE001
        print(f"[d1_reloc] 读取出发点失败: {exc}", flush=True)

    # 更新Odin1配置文件, 2重定位
    params = {
        "custom_map_mode": 2,
        "use_host_ros_time": 2,
        "tf_extra_publish_rate": 50,
        "cloud_raw_confidence_threshold": 100,    # 点云可信值，默认35
        "relocalization_map_abs_path": os.path.join(map_dir, map_bin),
        "mapping_result_dest_dir": map_dir,
        # RGB 流 1600x1296@10fps 编码+发布占用明显 CPU,巡航不需要;
        # 2026-11-21 现场:板子 6 核打满会饿死底盘 RT 控制与桥接执行器,巡航阶段关 RGB
        "sendrgb": 0,
        "sendrgbcompressed": 0,
        "sendcloudrender": 0,
    }
    # 每次启动都显式写入 custom_init_pos：有有效出发点用出发点，
    # 否则显式复位为地图原点。update_odin1_config 只替换已有键、不新增键，
    # 若不写复位值，上次巡检写入的旧锚点(旧地图坐标系)会残留在 yaml 中，
    # 新地图下锚点偏移超过 search_radius(4m) 时重定位失败或大幅变慢
    # (2026-11-29 审计 P1，2026-11-30 修复)。
    params["custom_init_pos"] = init_pose if init_pose is not None else _INIT_POS_ORIGIN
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

    # senddepth: 0 可以不开启
    # pcd2depth_config_path = os.path.join(odin1_dir, "config", "control_command.yaml")
    # with open(pcd2depth_config_path, "r") as f:
    #     pcd2depth_params = yaml.safe_load(f)
    # pcd2depth_params["calib_file_path"] = calib_file_path
    # pcd2depth_node = Node(
    #     package="odin_ros_driver",
    #     executable="pcd2depth_ros2_node",
    #     name="pcd2depth_ros2_node",
    #     output="screen",
    #     namespace=nn,
    #     parameters=[pcd2depth_params],
    #     remappings=[
    #         ("/odin1/cloud_slam", "odin1/cloud_slam"),
    #         ("/odin1/depth_img_competetion", "odin1/depth_img_competetion"),
    #         ("/odin1/depth_img_competetion_cloud", "odin1/depth_img_competetion_cloud"),
    #         ("/odin1/image", "odin1/image"),
    #         ("/odin1/image/compressed", "odin1/image/compressed"),
    #     ],
    # )

    # sendreprojection: 0 可以不开启
    # reprojection_config_path = os.path.join(odin1_dir, "config", "control_command.yaml")
    # with open(reprojection_config_path, "r") as f:
    #     reprojection_params = yaml.safe_load(f)
    # reprojection_params["calib_file_path"] = calib_file_path
    # cloud_reprojection_node = Node(
    #     package="odin_ros_driver",
    #     executable="cloud_reprojection_ros2_node",
    #     name="cloud_reprojection_ros2_node",
    #     output="screen",
    #     namespace=nn,
    #     parameters=[reprojection_params],
    # )

    # odin1/overlay_image topic 没用
    # Image overlay node - overlays reprojected points on camera image
    # overlay_config_path = os.path.join(odin1_dir, "config", "control_command.yaml")
    # with open(overlay_config_path, "r") as f:
    #     overlay_params = yaml.safe_load(f)
    # image_overlay_node = Node(
    #     package="odin_ros_driver",
    #     executable="image_overlay_node",
    #     name="image_overlay_node",
    #     output="screen",
    #     namespace=nn,
    #     parameters=[overlay_params],
    #     remappings=[
    #         ("/odin1/image/undistorted", "odin1/image/undistorted"),
    #         ("/odin1/overlay_image", "odin1/overlay_image"),
    #         ("/odin1/reprojected_image", "odin1/reprojected_image"),
    #     ],
    # )


    config_file = os.path.join(d1_nav_bringup_share, 'config', 'Pointcloud2d_3d.yaml')

    # 定义 pointcloud_to_laserscan 节点
    pc2l_node = Node(
        condition=IfCondition(use_scan),
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='Pointcloud2d_3d',  
        namespace=nn,
        output='screen',
        parameters=[config_file],
        remappings=[
            ('cloud_in', 'odin1/cloud_raw'),   # 输入3d点云
            ('scan', 'scan')                    # 输出2d点云
        ]
    )

    # Odin 重定位 TF 可能长时间不刷新，导致 Nav2 Transform data too old；
    # 在 d1_nav 内做持续刷新适配，不改厂商驱动。
    tf_refresh_node = Node(
        package="d1_nav_bringup",
        executable="tf_refresh",
        name="tf_refresh",
        output="screen",
        respawn=True,
        respawn_delay=2.0,
    )

    # 单点/多点共用：持续缓存 map->base_link，控制台地图毫秒级读取狗位。
    pose_cache_node = Node(
        package="d1_nav_bringup",
        executable="pose_cache",
        name="pose_cache",
        output="screen",
        respawn=True,
        respawn_delay=2.0,
    )

    # robot_state_pub_node1要在odin1_state_pub_node后面启动，
    # 不然2个同时发布/robot_description topic,
    # 导致joint_state_publisher_gui读到没有关节的robot_description, 无法正常显示
    nodes = [
        odin1_state_pub_node,
        robot_state_pub_node1,
    ]

    if nn != "":
        nodes.append(static_base_to_base_node)

    nodes.extend(
        [
            host_sdk_node,
            tf_refresh_node,
            pose_cache_node,
            # pcd2depth_node,
            # cloud_reprojection_node,
            # image_overlay_node,
            wait_robot_desc_ready,
            pc2l_node,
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
            "use_scan", default_value="false", description="是否点云转激光PC_to_SCAN"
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
            default_value="map_20260914_081612.bin",
            description="odin1重定位的map文件, .bin结尾",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "d1_publish",
            default_value="False",
            description="是否发布D1的robot_description和joint_state",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "assembly_mode",
            default_value="",
            description="必填。D1物理拼接尺寸: split(单机) / combined(两机合体)，仅站立profile",
        )
    )

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )

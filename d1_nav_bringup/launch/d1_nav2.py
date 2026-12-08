"""
导航启动文件
基于ROS 2 Humble / Nav2
"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    OpaqueFunction,
    DeclareLaunchArgument,
    GroupAction,
    TimerAction,
)

from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare
from launch_ros.descriptions import ParameterFile

from nav2_common.launch import RewrittenYaml


def launch_setup(context, *args, **kwargs):
    nn = os.environ.get("ROBOT_NS", "")  # source /opt/d1_ros2/namespace.sh 才有值
    topic_prefix = ("/" + nn) if nn != "" else ""

    # d1实体上实际urdf是ddt_bringup里的two_robot.xacro，这里使用d1_description里的robot.xacro，兼容测试环境没有ddt_bringup包
    d1_nav_bringup_share = get_package_share_directory("d1_nav_bringup")

    # nav2导航配置
    namespace = nn
    use_namespace = LaunchConfiguration("use_namespace", default="True")
    nav_param_suff = LaunchConfiguration("nav_param_suff", default="").perform(context)
    use_scan = LaunchConfiguration("use_scan", default="false")
    use_scan360 = LaunchConfiguration("use_scan360", default="false")
    assembly_mode = (
        LaunchConfiguration("assembly_mode", default="")
        .perform(context)
        .strip()
        .lower()
    )
    if assembly_mode not in ("split", "combined"):
        raise RuntimeError(f"assembly_mode must be split or combined, got: {assembly_mode}")
    pc_filter_flag = LaunchConfiguration("pc_filter_flag", default="true")
    
    map_dir = LaunchConfiguration("map_dir").perform(context)
    map_yaml = LaunchConfiguration("map_yaml").perform(context)
    nav_map_dir = LaunchConfiguration("nav_map_dir").perform(context)
    nav_map_dir = nav_map_dir if nav_map_dir != "" else map_dir    
    map_yaml_file = os.path.join(nav_map_dir, map_yaml)
    print("map_dir:" + map_dir )
    print("map_yaml:" + map_yaml)
    print("nav_map_dir:" + nav_map_dir)
    print("map_yaml_file:" + map_yaml_file)

    use_sim_time = LaunchConfiguration("use_sim_time", default="False")
    autostart = LaunchConfiguration("autostart", default="true")
    nav2_start_delay = float(LaunchConfiguration("nav2_start_delay", default="0.0").perform(context))
    flag_scan = use_scan.perform(context).lower()
    flag_scan360 = use_scan360.perform(context).lower()
    if nav_param_suff == "scan" and flag_scan != "true":
        print(
            "[d1_nav2] WARNING: nav_param_suff=scan 但 use_scan!=true，请确保外部已发布 /scan（经 d1_nav.launch.py 启动会自动联动 use_scan=true）"
        )
    if nav_param_suff == "scan360" and flag_scan360 != "true":
        print(
            "[d1_nav2] WARNING: nav_param_suff=scan360 但 use_scan360!=true，请经 d1_nav.launch.py 启动或显式 use_scan360:=true"
        )
    # 路线A(2026-12-07):scan360 变体 = sliding_map 输出 /scan_360 直连 obstacle_layer;
    # sliding_map 以 /scan(PC_to_SCAN) 为输入,故 scan360 优先级高于 scan。
    if flag_scan360 == "true":
        nav_param_suff = "scan360"
    elif flag_scan == "true":
        nav_param_suff = "scan"
    param_yaml = "d1_nav2_params.yaml" if nav_param_suff == "" else "d1_nav2_params_" + nav_param_suff + ".yaml"

    params_file = os.path.join(d1_nav_bringup_share, "config", param_yaml)
    print("nav_param_file:" + params_file)
    print(f"assembly_mode:{assembly_mode} (standing profile)")
    use_composition = LaunchConfiguration("use_composition", default="True")
    use_respawn = LaunchConfiguration("use_respawn", default="False")
    log_level = LaunchConfiguration("log_level", default="info")
    use_filter = pc_filter_flag.perform(context).lower() == "true"
    cloud_topic = "odin1/cloud_filtered" if use_filter else "odin1/cloud_raw"
    bt_through_poses_xml = os.path.join(d1_nav_bringup_share, "config", "d1_nav_through_poses.xml")
    param_substitutions = {
        "use_sim_time": use_sim_time,
        "yaml_filename": map_yaml_file,
        "bt_navigator.ros__parameters.default_nav_through_poses_bt_xml": bt_through_poses_xml,
        "local_costmap.local_costmap.ros__parameters.footprint": (
            "[[0.1875, 0.2465], [0.1875, -0.2465], "
            "[-0.1875, -0.2465], [-0.1875, 0.2465]]"
            if assembly_mode == "split" else
            "[[0.375, 0.2465], [0.375, -0.2465], "
            "[-0.375, -0.2465], [-0.375, 0.2465]]"
        ),
        "global_costmap.global_costmap.ros__parameters.footprint": (
            "[[0.1875, 0.2465], [0.1875, -0.2465], "
            "[-0.1875, -0.2465], [-0.1875, 0.2465]]"
            if assembly_mode == "split" else
            "[[0.375, 0.2465], [0.375, -0.2465], "
            "[-0.375, -0.2465], [-0.375, 0.2465]]"
        ),
    }
    if nav_param_suff not in ("scan", "scan360"):
        # 点云话题重写（2026-11-29 审计修正）：
        # - RewrittenYaml 只对 yaml 中已存在的路径生效，静默跳过不存在的路径，
        #   因此 voxel/obstacle 两套路径同时提供，命中哪个取决于当前变体的图层结构。
        # - base 变体用 voxel_layer（实测 6 层路径替换生效）；obs 变体用 obstacle_layer。
        #   两套都写上，pc_filter_flag=false 时才能把代价图源切到 cloud_raw，
        #   否则 costmap 订阅无人发布的 cloud_filtered → 避障静默致盲。
        # - scan/scan360 变体的 obstacle_layer 源是激光话题(/scan、odin1/scan_360,
        #   由 PC_to_SCAN/sliding_map 链发布),不受 pc_filter_flag 控制,
        #   故 use_scan/use_scan360=true 时完全不加云话题重写。
        param_substitutions.update({
            "local_costmap.local_costmap.ros__parameters.voxel_layer.odin_cloud.topic": cloud_topic,
            "global_costmap.global_costmap.ros__parameters.voxel_layer.odin_cloud.topic": cloud_topic,
            "local_costmap.local_costmap.ros__parameters.obstacle_layer.odin_cloud.topic": cloud_topic,
            "global_costmap.global_costmap.ros__parameters.obstacle_layer.odin_cloud.topic": cloud_topic,
            # collision_monitor 观测源与 costmap 保持一致(2026-11-30 恢复节点时补齐,
            # 避免 pc_filter_flag:=false 时监控订阅无人发布的 cloud_filtered 静默失效
            # ——同 2026-11-29 审计 P2-3 教训)。该键仅 base 变体存在,
            # obs/scan 无此段,被 RewrittenYaml 静默跳过。
            "collision_monitor.ros__parameters.odin_cloud.topic": cloud_topic,
        })
        # static_layer 的 map_topic 不需要重写：humble Costmap2DROS 默认
        # map_topic = parent_namespace + "/map"（costmap_2d_ros.cpp:85），
        # PushRosNamespace 下自动指向 /<ns>/map，与 map_server 发布一致。
        # 原先的点路径重写因目标键在 yaml 中不存在，一直是静默空操作（RewrittenYaml
        # 不创建新键），2026-11-25 贴墙问题的真实根因是当时 static_layer enabled:false。

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    lifecycle_nodes = [
        "map_server",
        "planner_server",
        "smoother_server",
        "behavior_server",
        "controller_server",
        "velocity_smoother",
        "bt_navigator",
        "waypoint_follower",
        # collision_monitor 2026-11-25 移除(时间戳滞后 2~3.4s 刷警告白烧 CPU);
        # 2026-11-30 恢复:感知源已切 cloud_raw(P1-1 方案A,见
        # docs/20261130/D1避障能力分析-20261130.md §4),时间戳预期新鲜;
        # 其点云回调负载由 pointcloud_filter frame_stride 抽帧对冲。
        # 2026-12-04 方案A:停用 collision_monitor 防止窄道 STOP 锁死原地转向/倒车,
        # 前向减速观察与防撞限速交由 pointcloud_filter(forward_zone) + d1_sdk_bridge(cmd_vel_smoothed) 处理。
        # "collision_monitor",
    ]

    if(pc_filter_flag.perform(context).lower() == "true"):
        pc_remappings = ("/odin1/cloud_raw", topic_prefix + "/odin1/cloud_filtered")
    else:
        pc_remappings = ("/odin1/cloud_raw", topic_prefix + "/odin1/cloud_raw")
    
    # 启动Nav2导航栈
    nav2_bringup_cmd_group = GroupAction(
        [
            PushRosNamespace(condition=IfCondition(use_namespace), namespace=namespace),
            # map server
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                # remappings=remappings,
            ),
            Node(
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                remappings=[
                    ("cmd_vel", "cmd_vel_nav"),
                    ("/odin1/cloud_slam", topic_prefix + "/odin1/cloud_slam"),
                    ("/scan", topic_prefix + "/scan"),
                    pc_remappings,
                ],
            ),
            Node(
                package="nav2_smoother",
                executable="smoother_server",
                name="smoother_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                # remappings=remappings,
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                remappings=[
                    ("/odin1/cloud_slam", topic_prefix + "/odin1/cloud_slam"),
                    ("/scan", topic_prefix + "/scan"),
                    pc_remappings,
                ],
            ),
            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                # 恢复行为(spin/backup)的 cmd_vel 必须并入 Nav2 速度链 cmd_vel_nav,
                # 否则 sdk_command_node(订阅 cmd_vel_nav)收不到,脱困动作全部超时
                # (2026-11-21 现场踩坑)。cmd_vel_teleop 等其他话题不受同名 remap 影响。
                remappings=[("cmd_vel", "cmd_vel_nav")],
            ),
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                # remappings=remappings,
            ),
            Node(
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                # remappings=remappings,
            ),
            Node(
                package="nav2_velocity_smoother",
                executable="velocity_smoother",
                name="velocity_smoother",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
                remappings=[
                    # Nav2 专用速度链，避免与官方遥控争抢 cmd_vel
                    ("cmd_vel", "cmd_vel_nav"),
                ],
            ),
            Node(
                package="nav2_collision_monitor",
                executable="collision_monitor",
                name="collision_monitor",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                arguments=["--ros-args", "--log-level", log_level],
                parameters=[
                    {"use_sim_time": use_sim_time},
                    {"autostart": autostart},
                    {"node_names": lifecycle_nodes},
                    # 2026-11-30 减负(A5):高负载起栈时激活服务易超时,lifecycle 卡死
                    # (现场 18:21 起栈 load 20 时 8/9 节点停在 inactive)。
                    # 放宽 bond 时间窗:humble 默认 bond_timeout 4s / respawn 10s
                    # (lifecycle_manager.cpp:44-46),放大到 15s/30s 给节点激活留余量。
                    {"bond_timeout": 15.0},
                    {"bond_respawn_max_duration": 30.0},
                ],
            ),
        ]
    )

    package_directory = get_package_share_directory("pointcloud_filter")
    config_file_path = os.path.join(package_directory, 'config', "pointcloud_filter.yaml")    
    pcl_filter_node = Node(
        condition=IfCondition(pc_filter_flag),
        package='pointcloud_filter',
        executable='pointcloud_filter',
        namespace=nn,
        output='screen',
        parameters=[config_file_path, {"geometry.mode": assembly_mode}],
    )

    # sliding_map(路线A 2026-12-07):/scan + odom -> 盲区衰减记忆 -> odin1/scan_360 + 调试栅格
    sliding_map_node = Node(
        condition=IfCondition(use_scan360),
        package="sliding_map",
        executable="sliding_map",
        name="sliding_map",
        namespace=nn,
        output="screen",
        parameters=[
            os.path.join(
                get_package_share_directory("sliding_map"), "config", "sliding_map.yaml"
            )
        ],
    )

    # 转换速度topic
    sdk_command_node = Node(
        package="d1_sdk_bridge",
        executable="sdk_command_node",
        name="sdk_command_node",
        namespace=nn,
        output="screen",
        parameters=[
            os.path.join(
                get_package_share_directory("d1_sdk_bridge"), "config", "param.yaml"
            )
        ],
    )

    rviz_config_dir = os.path.join(d1_nav_bringup_share, "rviz", "d1_nav2.rviz")
    rviz2 = Node(
        condition=IfCondition(LaunchConfiguration("show_rviz")),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_dir],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
        namespace=nn,
        # remappings=[
        #     ("/initialpose", nn + "/initialpose"),
        #     ("/robot_description", nn + "/robot_description"),
        #     ("/map", nn + "/map"),
        #     ("/map_updates", nn + "/map_updates"),
        # ],
    )

    # robot_state_pub_node1要在odin1_state_pub_node后面启动，
    # 不然2个同时发布/robot_description topic,
    # 导致joint_state_publisher_gui读到没有关节的robot_description, 无法正常显示
    nodes = []

    nav2_stack = nav2_bringup_cmd_group
    if nav2_start_delay > 0.0:
        nav2_stack = TimerAction(period=nav2_start_delay, actions=[nav2_bringup_cmd_group])

    nodes.extend(
        [
            pcl_filter_node,
            sliding_map_node,
            nav2_stack,
            sdk_command_node,
            rviz2,
        ]
    )

    return nodes


def generate_launch_description():
    """
    生成Launch描述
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
            "assembly_mode",
            default_value="",
            description="必填。D1物理拼接尺寸: split(单机) / combined(两机合体)，仅站立profile",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_scan360",
            default_value="false",
            description="是否启用 sliding_map 输出 /scan_360(需 use_scan 提供 /scan 输入)",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "pc_filter_flag",
            default_value="true",
            description="是否启用点云过滤",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "nav_param_suff", default_value="", description="nav2导航参数后缀, 空/scan/obs/shim"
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
            "nav_map_dir",
            default_value="",
            description="导航map的目录, 默认map_dir",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "map_yaml",
            default_value="map_0914.yaml",
            description="导航map的yaml文件",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "nav2_start_delay",
            default_value="0.0",
            description="延迟启动 Nav2 lifecycle 栈（秒）",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "autostart",
            default_value="true",
            description="Nav2 lifecycle_manager autostart",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "show_rviz",
            default_value="true",
            description="是否启动 rviz2（现场巡检 false，2026-11-25 减负）",
        )
    )

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )

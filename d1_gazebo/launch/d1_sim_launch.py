import os
import xacro
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    launch_file_dir = os.path.join(get_package_share_directory("d1_gazebo"), "launch")
    pkg_gazebo_ros = get_package_share_directory("gazebo_ros")

    sim_mode = LaunchConfiguration("sim", default="true")

    robot = "d1h"
    d1_description_share = get_package_share_directory("d1_description")
    rl_controller_share = get_package_share_directory("rl_controller")

    use_sim_time = LaunchConfiguration("use_sim_time", default="true")
    x_pose = LaunchConfiguration("x_pose", default="-1.5")
    y_pose = LaunchConfiguration("y_pose", default="-0.7")

    world = os.path.join(
        get_package_share_directory("turtlebot3_gazebo"),
        "worlds",
        # "turtlebot3_world.world",
        "empty_world.world",
    )
    # world = "/home/robot/work/learn/pointcloud2gazebo/worlds/pointcloud2gazebo.world"

    robot_xacro_path = os.path.join(
        get_package_share_directory(robot + "_description"),
        "xacro",
        "robot_do1.xacro",
    )

    robot_description = xacro.process_file(
        robot_xacro_path, mappings={"hw_env": "gazebo" if sim_mode else "hw"}
    ).toxml()
    robot_description = robot_description.replace(
        "package://d1_description",
        "file://" + d1_description_share,
    )
    robot_description = robot_description.replace(
        "package://d1h_description",
        "file://" + get_package_share_directory("d1h_description"),
    )
    if sim_mode:
        robot_description = robot_description.replace(
            get_package_share_directory("gazebo_bridge") + "/config/controllers.yaml",
            os.path.join(rl_controller_share, "config", "d1", "controllers.yaml"),
        )

    print(robot_description)

    nodes = []
    if sim_mode:
        gazebo = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [
                    os.path.join(get_package_share_directory("gazebo_ros"), "launch"),
                    "/gazebo.launch.py",
                ]
            ),
            launch_arguments={
                "world": world,
                "pause": "false",
                "verbose": "false",
            }.items(),
        )

        spawn_entity = Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            arguments=[
                "-topic",
                "robot_description",
                "-entity",
                "d1_odin",
                "-x",
                x_pose,
                "-y",
                y_pose,
                "-z",
                "0.65",
            ],
            output="screen",
        )

        joint_state_broadcaster_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager",
                "controller_manager",
            ],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )

        imu_sensor_broadcaster_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "imu_sensor_broadcaster",
                "--controller-manager",
                "controller_manager",
            ],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )

        rl_controller_spawner = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "d1_rl_controller",
                "--controller-manager",
                "controller_manager",
            ],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )

        # 测试用，发布odom到odin1_base_link的静态变换
        # static_odom_to_base_node = Node(
        #     package="tf2_ros",
        #     executable="static_transform_publisher",
        #     name="static_odom_to_base_link",
        #     output="screen",
        #     arguments=["0", "0", "0", "0", "0", "0", "odom", "odin1_base_link"],
        # )

        odin1_dir = get_package_share_directory("odin_ros_driver")
        odin1_config_path = os.path.join(odin1_dir, "config", "control_command.yaml")
        calib_file_path = os.path.join(odin1_dir, "config", "calib.yaml")

        host_sdk_node = Node(
            package="odin_ros_driver",
            executable="host_sdk_sample",
            name="host_sdk_sample",
            output="screen",
            parameters=[{"config_file": odin1_config_path}, {"use_sim_time": True}],
        )

        pcd2depth_config_path = os.path.join(
            odin1_dir, "config", "control_command.yaml"
        )
        with open(pcd2depth_config_path, "r") as f:
            pcd2depth_params = yaml.safe_load(f)
        pcd2depth_params["calib_file_path"] = calib_file_path
        pcd2depth_node = Node(
            package="odin_ros_driver",
            executable="pcd2depth_ros2_node",
            name="pcd2depth_ros2_node",
            output="screen",
            parameters=[pcd2depth_params, {"use_sim_time": True}],
        )

        # Cloud reprojection node
        reprojection_config_path = os.path.join(
            odin1_dir, "config", "control_command.yaml"
        )
        with open(reprojection_config_path, "r") as f:
            reprojection_params = yaml.safe_load(f)
        reprojection_params["calib_file_path"] = calib_file_path
        cloud_reprojection_node = Node(
            package="odin_ros_driver",
            executable="cloud_reprojection_ros2_node",
            name="cloud_reprojection_ros2_node",
            output="screen",
            parameters=[reprojection_params, {"use_sim_time": True}],
        )

        # Image overlay node - overlays reprojected points on camera image
        overlay_config_path = os.path.join(odin1_dir, "config", "control_command.yaml")
        with open(overlay_config_path, "r") as f:
            overlay_params = yaml.safe_load(f)
        image_overlay_node = Node(
            package="odin_ros_driver",
            executable="image_overlay_node",
            name="image_overlay_node",
            output="screen",
            parameters=[overlay_params, {"use_sim_time": True}],
        )

        nodes.extend(
            [
                gazebo,
                spawn_entity,
                joint_state_broadcaster_spawner,
                imu_sensor_broadcaster_spawner,
                rl_controller_spawner,
                # static_odom_to_base_node,
                # host_sdk_node,
                # pcd2depth_node,
                # cloud_reprojection_node,
                # image_overlay_node,
            ]
        )

    # 发布机器人的状态
    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": True},
        ],
    )
    nodes.extend([robot_state_pub_node])

    ld = LaunchDescription(nodes)

    # Add the commands to the launch description
    # ld.add_action(gzserver_cmd)
    # ld.add_action(gzclient_cmd)
    # ld.add_action(gazebo)
    # ld.add_action(robot_state_pub_node)
    # ld.add_action(spawn_turtlebot_cmd)

    return ld

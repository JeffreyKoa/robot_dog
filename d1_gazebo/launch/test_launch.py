import os

import yaml

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def generate_launch_description():

    sim_mode = True

    d1_description_share = get_package_share_directory("d1_description")
    rl_controller_share = get_package_share_directory("rl_controller")

    robot_description = read_urdf(
        sim_mode, d1_description_share, rl_controller_share, "robot.xacro"
    )
    robot_description2 = read_urdf(
        sim_mode, d1_description_share, rl_controller_share, "test_do1.xacro"
    )

    print(robot_description)
    print("------")
    print(robot_description2)

    robot_state_pub_node1 = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher1",
        output="screen",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": False},
        ],
    )

    robot_state_pub_node2 = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher2",
        output="screen",
        parameters=[
            {"robot_description": robot_description2},
            {"use_sim_time": False},
        ],
    )

    joint_state_publisher_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
    )

    odin1_dir = get_package_share_directory("odin_ros_driver")
    odin1_config_path = os.path.join(odin1_dir, "config", "control_command.yaml")
    calib_file_path = os.path.join(odin1_dir, "config", "calib.yaml")

    host_sdk_node = Node(
        package="odin_ros_driver",
        executable="host_sdk_sample",
        name="host_sdk_sample",
        output="screen",
        parameters=[{"config_file": odin1_config_path}],
    )

    pcd2depth_config_path = os.path.join(odin1_dir, "config", "control_command.yaml")
    with open(pcd2depth_config_path, "r") as f:
        pcd2depth_params = yaml.safe_load(f)
    pcd2depth_params["calib_file_path"] = calib_file_path
    pcd2depth_node = Node(
        package="odin_ros_driver",
        executable="pcd2depth_ros2_node",
        name="pcd2depth_ros2_node",
        output="screen",
        parameters=[pcd2depth_params],
    )

    # Cloud reprojection node
    reprojection_config_path = os.path.join(odin1_dir, "config", "control_command.yaml")
    with open(reprojection_config_path, "r") as f:
        reprojection_params = yaml.safe_load(f)
    reprojection_params["calib_file_path"] = calib_file_path
    cloud_reprojection_node = Node(
        package="odin_ros_driver",
        executable="cloud_reprojection_ros2_node",
        name="cloud_reprojection_ros2_node",
        output="screen",
        parameters=[reprojection_params],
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
        parameters=[overlay_params],
    )

    ld = LaunchDescription()

    ld.add_action(robot_state_pub_node1)
    ld.add_action(robot_state_pub_node2)
    # ld.add_action(host_sdk_node)
    # ld.add_action(pcd2depth_node)
    # ld.add_action(cloud_reprojection_node)
    # ld.add_action(image_overlay_node)
    ld.add_action(joint_state_publisher_gui)

    return ld


def read_urdf(
    sim_mode, d1_description_share, rl_controller_share, filename="robot.xacro"
):

    robot_xacro_path = os.path.join(
        d1_description_share,
        "xacro",
        filename,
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
    return robot_description

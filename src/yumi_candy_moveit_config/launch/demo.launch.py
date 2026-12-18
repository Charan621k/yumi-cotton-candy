"""YuMi + MoveIt 2 + ros2_control (mock hardware) + RViz, for ROS 2 Jazzy.

    ros2 launch yumi_candy_moveit_config demo.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("yumi", package_name="yumi_candy_moveit_config")
        .robot_description(file_path="config/yumi.urdf.xacro")
        .robot_description_semantic(file_path="config/yumi.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_scene_monitor(publish_robot_description=True,
                                publish_robot_description_semantic=True)
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )
    pkg = get_package_share_directory("yumi_candy_moveit_config")
    ros2_controllers = os.path.join(pkg, "config", "ros2_controllers.yaml")
    use_rviz = LaunchConfiguration("rviz")

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), {"use_sim_time": False}],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", os.path.join(pkg, "config", "moveit.rviz")],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ],
        condition=IfCondition(use_rviz),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="log",
        parameters=[moveit_config.robot_description],
    )

    # Jazzy: controller_manager reads the URDF from the /robot_description topic.
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[ros2_controllers],
        remappings=[("~/robot_description", "/robot_description")],
        output="screen",
    )

    spawners = [
        Node(package="controller_manager", executable="spawner", arguments=[name, "-c", "/controller_manager"])
        for name in ["joint_state_broadcaster", "left_arm_controller", "right_arm_controller",
                     "left_gripper_controller", "right_gripper_controller"]
    ]

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        robot_state_publisher,
        ros2_control_node,
        *spawners,
        move_group,
        rviz,
    ])

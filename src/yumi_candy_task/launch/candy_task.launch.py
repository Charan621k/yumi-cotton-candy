"""Run the cotton-candy sequence. Start demo.launch.py first (in another terminal).

    ros2 launch yumi_candy_task candy_task.launch.py speed:=0.4 spin_sweeps:=6
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("yumi", package_name="yumi_candy_moveit_config")
        .robot_description(file_path="config/yumi.urdf.xacro")
        .robot_description_semantic(file_path="config/yumi.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )
    args = [
        DeclareLaunchArgument("speed", default_value="0.4", description="velocity/acceleration scaling 0..1"),
        DeclareLaunchArgument("spin_sweeps", default_value="6", description="wrist sweeps while floss collects"),
        DeclareLaunchArgument("pour_seconds", default_value="2.5"),
    ]
    task = Node(
        package="yumi_candy_task",
        executable="candy_task",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            {
                "speed": ParameterValue(LaunchConfiguration("speed"), value_type=float),
                "spin_sweeps": ParameterValue(LaunchConfiguration("spin_sweeps"), value_type=int),
                "pour_seconds": ParameterValue(LaunchConfiguration("pour_seconds"), value_type=float),
            },
        ],
    )
    return LaunchDescription(args + [task])

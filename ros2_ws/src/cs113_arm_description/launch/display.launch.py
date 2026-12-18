"""RViz2 only: view the CS-113 arm and move every joint with sliders.

    ros2 launch cs113_arm_description display.launch.py            # with slider GUI
    ros2 launch cs113_arm_description display.launch.py gui:=false
"""
import os
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("cs113_arm_description")
    xacro_file = os.path.join(share, "urdf", "cs113_arm.urdf.xacro")
    rviz_config = os.path.join(share, "rviz", "cs113_arm.rviz")
    gui = LaunchConfiguration("gui")

    # quoted, so a workspace path with spaces still works
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", shlex.quote(xacro_file), " sim_mode:=none"]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Show the joint slider GUI"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="screen",
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            condition=IfCondition(gui),
            output="screen",
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            condition=UnlessCondition(gui),
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
        ),
    ])
